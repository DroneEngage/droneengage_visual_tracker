#include "tracker_sim.hpp"

#include <algorithm>
#include <cmath>

using namespace de::tracker;


CSimFrameSource* CSimFrameSource::s_active = nullptr;

std::mutex& CSimFrameSource::activeMutex()
{
    static std::mutex m;
    return m;
}


CSimFrameSource::~CSimFrameSource()
{
    close();
}


bool CSimFrameSource::open(const std::string& source_path,
                           int desired_width, int desired_height)
{
    // the feed is the source; a config path is accepted but unused so a
    // sim run needs no /dev/video node at all
    (void)source_path;

    {
        std::lock_guard<std::mutex> lock(activeMutex());
        m_width  = (desired_width > 0)  ? desired_width  : 640;
        m_height = (desired_height > 0) ? desired_height : 480;
        m_background = makeBackground();
        m_opened = true;
        s_active = this;
    }
    return true;
}


void CSimFrameSource::close()
{
    {
        std::lock_guard<std::mutex> lock(activeMutex());
        if (s_active == this) s_active = nullptr;
    }
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_opened = false;
        m_frames.clear();
    }
    m_cv.notify_all();
}


void CSimFrameSource::pushTargets(const Json_de& data)
{
    std::lock_guard<std::mutex> lock(activeMutex());
    if (s_active != nullptr) s_active->onTrackTargets(data);
}


void CSimFrameSource::onTrackTargets(const Json_de& data)
{
    cv::Mat frame;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_opened.load()) return;
        frame = drawFrame(data);
        if (m_frames.size() >= MAX_QUEUED_FRAMES) m_frames.pop_front();
        m_frames.push_back(frame);
    }
    m_cv.notify_one();
}


bool CSimFrameSource::read(cv::Mat& frame)
{
    std::unique_lock<std::mutex> lock(m_mutex);
    if (!m_cv.wait_for(lock, std::chrono::milliseconds(READ_TIMEOUT_MS),
                       [this] { return !m_frames.empty() || !m_opened.load(); })) {
        return false;
    }
    if (m_frames.empty()) return false;
    frame = std::move(m_frames.front());
    m_frames.pop_front();
    return true;
}


cv::Mat CSimFrameSource::makeBackground() const
{
    // uniform noise in the dark half of the byte range so the bright
    // target patches stand out against it; seeded once per (seed, size)
    cv::Mat background(m_height, m_width, CV_8UC3);
    std::mt19937_64 rng =
        de::sim::context().rng("tracker", "background", m_width, m_height);
    const size_t total = background.total() * background.elemSize();
    for (size_t i = 0; i < total; ++i) {
        background.data[i] = static_cast<uchar>(rng() & 0x7f);
    }
    return background;
}


const cv::Mat& CSimFrameSource::targetTexture(const std::string& trk)
{
    const auto it = m_target_textures.find(trk);
    if (it != m_target_textures.end()) return it->second;

    // a canonical noise patch in the bright half of the byte range;
    // resized onto the box on every draw, so the same trk keeps
    // identical pixels between frames - the features CSRT holds on to
    constexpr int PATCH_SIZE = 128;
    cv::Mat patch(PATCH_SIZE, PATCH_SIZE, CV_8UC3);
    std::mt19937_64 rng = de::sim::context().rng("tracker", "target", trk);
    const size_t total = patch.total() * patch.elemSize();
    for (size_t i = 0; i < total; ++i) {
        patch.data[i] = static_cast<uchar>(0x80 | (rng() & 0x7f));
    }
    return m_target_textures.emplace(trk, std::move(patch)).first->second;
}


cv::Mat CSimFrameSource::drawFrame(const Json_de& data)
{
    cv::Mat frame = m_background.clone();
    if (!data.is_object()) return frame;

    const Json_de targets = data.value("targets", Json_de::array());
    if (!targets.is_array()) return frame;
    for (const Json_de& target : targets) {
        if (!target.is_object()) continue;
        const Json_de box = target.value("box", Json_de::array());
        if (!box.is_array() || box.size() < 4) continue;
        if (!box[0].is_number() || !box[1].is_number()
            || !box[2].is_number() || !box[3].is_number()) continue;

        // box is [x, y, w, h], top-left origin, normalized 0..1; clamp
        // into the frame so a partially out-of-view box still draws
        const int rx = std::clamp(static_cast<int>(std::lround(box[0].get<double>() * m_width)),  0, m_width);
        const int ry = std::clamp(static_cast<int>(std::lround(box[1].get<double>() * m_height)), 0, m_height);
        const int rw = std::clamp(static_cast<int>(std::lround(box[2].get<double>() * m_width)),  0, m_width - rx);
        const int rh = std::clamp(static_cast<int>(std::lround(box[3].get<double>() * m_height)), 0, m_height - ry);
        if (rw <= 0 || rh <= 0) continue;

        const std::string trk = (target.contains("trk") && target["trk"].is_string())
            ? target["trk"].get<std::string>() : std::string();
        const cv::Mat& patch = targetTexture(trk);
        cv::Mat sized;
        cv::resize(patch, sized, cv::Size(rw, rh));
        sized.copyTo(frame(cv::Rect(rx, ry, rw, rh)));
    }
    return frame;
}


void CTrackerSim::init()
{
    // the base owns the isSim() gate, the truth writer and the feed
    // bind; a non-sim run leaves this inert
    if (!de::sim::CSensorDriverBase::init()) return;

    onFeedKind("track_targets",
        [this](const de::sim::FeedMessage& msg) { onTrackTargets(msg); });
}


void CTrackerSim::uninit()
{
    de::sim::CSensorDriverBase::uninit();
}


void CTrackerSim::onTrackTargets(const de::sim::FeedMessage& msg)
{
    CSimFrameSource::pushTargets(msg.data);
}
