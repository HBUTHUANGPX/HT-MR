#include "umr/view_viser.hpp"
#include "umr/smplx.hpp"
#include "umr/video_writer.hpp"
#include "umr/viser_bootstrap.hpp"
#include "umr/viser_capture_protocol.hpp"
#include "umr/viser_codec.hpp"
#include "umr/viser_delivery.hpp"
#include "umr/viser_gui.hpp"
#include "umr/viser_overlay.hpp"
#include "umr/viser_playback.hpp"
#include "umr/viser_png.hpp"
#include "umr/viser_point_cloud.hpp"
#include "umr/viser_render_requests.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <ctime>
#include <deque>
#include <fstream>
#include <future>
#include <iostream>
#include <mutex>
#include <sstream>
#include <thread>
#include <unistd.h>
namespace umr {
namespace {
volatile std::sig_atomic_t viewer_interrupted = 0;
void interrupt_viewer(int) { viewer_interrupted = 1; }
struct ViewerSignal {
  void (*previous)(int);
  ViewerSignal() {
    viewer_interrupted = 0;
    previous = std::signal(SIGINT, interrupt_viewer);
  }
  ~ViewerSignal() { std::signal(SIGINT, previous); }
};
double now() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
double number(const Value &v) {
  return v.kind == Value::Kind::Float ? v.real : std::stod(v.text);
}
double number(const Value &v, const char *k) { return number(*v.find(k)); }
const Value &required(const Value &v, const char *name) {
  auto p = v.find(name);
  if (!p)
    throw Error("KeyError", std::string("Missing Viser field: ") + name);
  return *p;
}
ViserPoint point(const Value &v) {
  if (v.kind != Value::Kind::Array || v.items.size() != 3)
    throw Error("ValueError", "Viser camera vector requires 3 numbers");
  return {number(v.items.at(0)), number(v.items.at(1)), number(v.items.at(2))};
}
Value vector(ViserPoint p) {
  auto out = Value::array();
  for (auto v : p)
    out.items.push_back(Value::floating(v));
  return out;
}
} // namespace
void run_viser_viewer(const std::filesystem::path &xml, const Array &input,
                      const Value &options, const Cache &overlays, double fps,
                      const std::filesystem::path &root, bool all_mode,
                      double all_distance) {
  ViewerSignal signals;
  char error[4096]{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
      mj_loadXML(xml.c_str(), nullptr, error, sizeof(error)), mj_deleteModel);
  if (!model)
    throw Error("ValueError", error);
  configure_view_model(model.get(), options);
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data(
      mj_makeData(model.get()), mj_deleteData);
  auto q = array_tensor(input).to(at::kDouble).contiguous();
  if (q.dim() != 2 || q.size(0) <= 0 || q.size(1) != model->nq)
    throw Error("ValueError", "Viser viewer requires valid nonempty qpos");
  fps = std::max(fps, 1e-6);
  auto set_frame = [&](int64_t frame) {
    std::copy_n(q.data_ptr<double>() + frame * q.size(1), q.size(1),
                data->qpos);
    mj_forward(model.get(), data.get());
  };
  set_frame(0);
  auto fixed = prepare_view_camera(input, options);
  auto look = array_tensor(fixed[0].second).contiguous();
  double distance = array_tensor(fixed[1].second).item<double>();
  ViserCameraState camera;
  std::copy_n(look.data_ptr<double>(), 3, camera.initial_lookat.begin());
  if (all_mode) {
    camera.initial_lookat = {0., 0., .7};
    distance = all_distance;
  }
  const std::string title = all_mode ? "UMR Multi-Robot Retarget Viewer"
                                     : options.find("viser_label")->text;
  camera.initial_position = viser_camera_position(
      camera.initial_lookat, distance, number(options, "camera_azimuth"),
      number(options, "camera_elevation"));
  camera.target = camera.anchor = camera.initial_lookat;
  camera.mode = options.find("camera_mode")->text;
  camera.smooth = number(options, "camera_smooth");
  camera.follow = options.find("lock_camera")->truth();
  std::recursive_mutex mutex;
  ViserDelivery delivery;
  ViserScene scene;
  ViserGui gui;
  auto state = parse_json(
      R"({"frame":0,"playing":false,"speed":1.0,"loop":false,"recording":false,"record_stopping":false,"playback_clock_reset":false})");
  state.set("playing", Value::logical(!options.find("paused")->truth()));
  state.set("loop", *options.find("loop"));
  auto bootstrap =
      viser_bootstrap(title, viser_uuid4().substr(0, 8), camera.initial_lookat,
                      camera.initial_position);
  for (size_t i = 0; i + 3 < bootstrap.items.size(); ++i)
    delivery.broadcast.push({bootstrap.items[i], {}, {}, {}});
  scene.node("FrameMessage", "/world", scene.defaults("FrameMessage"));
  scene.node("GridMessage", "/world/ground", scene.defaults("GridMessage"));
  scene.node("AmbientLightMessage", "/lights/ambient",
             scene.defaults("AmbientLightMessage"));
  scene.node("DirectionalLightMessage", "/lights/key",
             scene.defaults("DirectionalLightMessage"), {3.5, -4.5, 6.});
  scene.add_model(model.get(), data.get());
  std::map<std::string, std::unique_ptr<ViserPointCloud>> clouds;
  std::map<std::string, Array> source(overlays.begin(), overlays.end());
  auto initial =
      prepare_viser_overlay_frame(model.get(), data.get(), overlays, 0);
  std::map<std::string, Array> points(initial.begin(), initial.end());
  for (auto kind : {"source", "robot", "ground"}) {
    std::string k = kind;
    if (!points.contains(k + ".points"))
      continue;
    auto p = points.at(k + ".points"), c = points.at(k + ".colors");
    bool visible = true;
    if (k == "ground" && p.shape[0] == 0) {
      visible = false;
      p = make_array("<f4", {1, 3}, false, std::vector<std::byte>(12));
      c = make_array("|u1", {1, 3}, false,
                     {std::byte{255}, std::byte{20}, std::byte{10}});
    }
    auto name =
        "/world/overlays/" + std::string(k == "source"  ? "source_motion"
                                         : k == "robot" ? "robot_surface"
                                                        : "ground_contact");
    clouds[k] = std::make_unique<ViserPointCloud>(
        scene, name, p, c,
        std::max(k == "ground" ? .006 : .004,
                 array_tensor(source.at(k + ".radius")).item<double>() * 2),
        visible);
  }
  auto flush_scene = [&] {
    auto arrays =
        std::make_shared<std::vector<WireBytes>>(std::move(scene.buffers));
    scene.buffers.clear();
    for (auto &m : scene.messages.items) {
      ViserEnvelope envelope{m, arrays, {}, {}};
      if (m.find("type")->text == "PointCloudMessage") {
        auto name = m.find("name")->text;
        auto key = name.ends_with("source_motion")   ? "source"
                   : name.ends_with("robot_surface") ? "robot"
                                                     : "ground";
        envelope = clouds.at(key)->creation(m);
      }
      delivery.broadcast.push(std::move(envelope));
    }
    scene.messages.items.clear();
  };
  flush_scene();
  for (size_t i = bootstrap.items.size() - 3; i < bootstrap.items.size(); ++i)
    delivery.broadcast.push({bootstrap.items[i], {}, {}, {}});
  gui.playback_panel(title, q.size(0), fps, state.find("playing")->truth(),
                     state.find("loop")->truth(), camera.follow);
  gui.keyboard_shortcuts();
  auto flush_gui = [&] {
    for (auto &m : gui.messages.items) {
      ViserEnvelope e{m, {}, {}, {}};
      if (m.find("props"))
        e.live_props = gui.creation_props(m.find("uuid")->text);
      delivery.broadcast.push(std::move(e));
    }
    gui.messages.items.clear();
  };
  flush_gui();
  std::optional<uint64_t> camera_client;
  std::map<uint64_t, Value> client_cameras;
  auto camera_commands = [&] {
    if (camera_client)
      for (auto &m : camera.messages.items)
        delivery.send(*camera_client, {m, {}, {}, {}});
    camera.messages.items.clear();
    if (camera_client && client_cameras.contains(*camera_client)) {
      auto &c = client_cameras.at(*camera_client);
      if (camera.client_position)
        c.set("position", vector(*camera.client_position));
      if (camera.client_lookat)
        c.set("look_at", vector(*camera.client_lookat));
      if (camera.client_up)
        c.set("up_direction", vector(*camera.client_up));
      auto rotation = Value::array();
      for (auto x : camera.client_wxyz)
        rotation.items.push_back(Value::floating(x));
      c.set("wxyz", rotation);
    }
  };
  ViserTransport *transport_ptr = nullptr;
  const auto main_thread = std::this_thread::get_id();
  std::unique_lock<std::recursive_mutex> *active_state_lock = nullptr;
  struct ReleaseState {
    std::unique_lock<std::recursive_mutex> *lock;
    explicit ReleaseState(std::unique_lock<std::recursive_mutex> *p) : lock(p) {
      if (lock)
        lock->unlock();
    }
    ~ReleaseState() {
      if (lock)
        lock->lock();
    }
  };
  ViserRenderRequests requests;
  std::mutex render_mutex, event_mutex;
  struct Incoming {
    int kind;
    uint64_t client;
    Value message;
    ViserReplayCursor cursor;
  };
  std::deque<Incoming> incoming;
  std::vector<std::future<void>> snapshots;
  auto should_stop = [&] {
    auto p = std::getenv("UMR_VISER_TEST_STOP");
    return viewer_interrupted || (p && std::filesystem::exists(p));
  };
  auto send_private = [&](uint64_t id, Value message) {
    std::lock_guard lock(mutex);
    delivery.send(id, {std::move(message), {}, {}, {}});
    delivery.flush();
  };
  auto download = [&](uint64_t id, const std::string &filename,
                      std::span<const std::byte> content) {
    auto messages = viser_download_messages(viser_uuid4(), filename, content);
    for (auto &message : messages.items)
      send_private(id, std::move(message));
  };
  auto notify = [&](uint64_t id, const std::string &title,
                    const std::string &body, bool success) {
    send_private(id, viser_notification(viser_uuid4(), title, body, success));
  };
  auto timestamp_name = [](const std::string &prefix,
                           const std::string &suffix) {
    auto time = std::time(nullptr);
    std::tm local{};
    localtime_r(&time, &local);
    char text[32];
    std::strftime(text, sizeof(text), "%Y%m%d_%H%M%S", &local);
    return prefix + text + suffix;
  };
  auto render = [&](uint64_t id, int width, int height,
                    const std::string &format) {
    // Never wait for the render slot while holding the state lock: a snapshot
    // already occupying that slot needs the state lock to deliver its request.
    ReleaseState release(std::this_thread::get_id() == main_thread
                             ? active_state_lock
                             : nullptr);
    std::unique_lock render_lock(render_mutex);
    auto uuid = viser_uuid4();
    std::future<WireBytes> future;
    {
      std::lock_guard lock(mutex);
      auto found = client_cameras.find(id);
      if (found == client_cameras.end())
        throw Error("RuntimeError", "Render request failed: the client "
                                    "disconnected before returning a frame.");
      auto &client = found->second;
      std::array<double, 4> rotation;
      for (int i = 0; i < 4; ++i)
        rotation[i] = number(client.find("wxyz")->items.at(i));
      future = requests.begin(id, uuid);
      delivery.flush();
      delivery.send_after_broadcast(
          id, {viser_render_request(uuid, format, width, height,
                                    point(*client.find("position")), rotation,
                                    number(client, "fov")),
               {},
               {},
               {}});
    }
    while (future.wait_for(std::chrono::milliseconds(1)) !=
           std::future_status::ready) {
      if (should_stop())
        requests.stop();
      std::lock_guard lock(mutex);
      if (transport_ptr)
        delivery.pump(*transport_ptr, now());
    }
    auto bytes = future.get();
    if (bytes.empty())
      throw Error(
          "RuntimeError",
          "Render request failed: the client could not capture a frame.");
    try {
      return decode_viser_render(bytes);
    } catch (const std::exception &) {
      throw Error(
          "RuntimeError",
          "Render request failed: the client could not capture a frame.");
    }
  };
  auto snapshot = [&](uint64_t id) {
    std::erase_if(snapshots, [](auto &job) {
      if (job.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        return false;
      job.get();
      return true;
    });
    snapshots.push_back(std::async(std::launch::async, [&, id] {
      try {
        std::optional<ViserImage> image;
        double selected = 0.;
        for (double scale : {1.5, 1.25, 1.}) {
          try {
            int width = int(std::nearbyint(2560 * scale)),
                height = int(std::nearbyint(1440 * scale));
            auto candidate = render(id, width, height, "png");
            if (candidate.width != width || candidate.height != height)
              throw Error("RuntimeError", "unexpected snapshot size");
            if (candidate.channels == 4) {
              bool nonzero = false;
              for (size_t i = 3; i < candidate.pixels.size(); i += 4)
                nonzero |= candidate.pixels[i] != 0;
              if (!nonzero)
                throw Error("RuntimeError", "render is fully transparent");
            }
            image = std::move(candidate);
            selected = scale;
            break;
          } catch (const std::exception &e) {
            std::cerr << "[RetargetVis][Viser][WARN] " << scale
                      << "x snapshot failed: " << e.what() << '\n';
          }
        }
        if (!image)
          throw Error("RuntimeError", "All snapshot render sizes failed");
        auto rgb = viser_rgb_frame(*image, image->width, image->height);
        rgb = viser_resize_lanczos(rgb, 2560, 1440);
        auto content = encode_viser_png(rgb);
        auto filename = timestamp_name("umr_snapshot_", ".png");
        download(id, filename, content);
        std::ostringstream text;
        text << filename << " · 2560×1440 · " << selected << "× SSAA";
        notify(id, "Snapshot ready", text.str(), true);
      } catch (const std::exception &e) {
        notify(id, "Snapshot failed", e.what(), false);
      }
    }));
  };
  struct Recording {
    uint64_t client = 0;
    int width = 0, height = 0;
    double fps = 0;
    size_t frames = 0;
    std::filesystem::path path;
    std::string filename, error;
    std::unique_ptr<VideoWriter> writer;
    ~Recording() {
      std::error_code ec;
      if (!path.empty())
        std::filesystem::remove(path, ec);
    }
  };
  struct FinishedRecording {
    WireBytes bytes;
    std::string error;
  };
  std::shared_ptr<Recording> recording;
  std::future<FinishedRecording> finishing;
  auto finish_recording = [&] {
    if (!recording || finishing.valid())
      return;
    auto job = recording;
    finishing = std::async(std::launch::async, [job] {
      FinishedRecording result;
      result.error = job->error;
      try {
        if (job->writer) {
          job->writer->finish();
          job->writer.reset();
        }
      } catch (const std::exception &e) {
        if (result.error.empty())
          result.error = e.what();
      }
      if (result.error.empty()) {
        if (job->frames) {
          std::ifstream in(job->path, std::ios::binary);
          if (!in)
            result.error = "Cannot read recording output";
          else {
            std::string bytes{std::istreambuf_iterator<char>(in), {}};
            result.bytes.assign(
                reinterpret_cast<const std::byte *>(bytes.data()),
                reinterpret_cast<const std::byte *>(bytes.data() +
                                                    bytes.size()));
          }
        } else
          result.error = "No recording frames were captured.";
      }
      std::error_code ec;
      std::filesystem::remove(job->path, ec);
      return result;
    });
  };
  std::function<void()> capture_record = [&] {
    if (!recording || finishing.valid())
      return;
    try {
      auto frame = render(recording->client, recording->width,
                          recording->height, "jpeg");
      auto rgb = viser_rgb_frame(frame, recording->width, recording->height);
      if (!recording->writer) {
        auto ffmpeg = std::getenv("IMAGEIO_FFMPEG_EXE");
        recording->writer = std::make_unique<VideoWriter>(
            ffmpeg ? ffmpeg : "ffmpeg", recording->path, recording->width,
            recording->height, recording->fps);
      }
      recording->writer->append(
          {reinterpret_cast<const std::byte *>(rgb.pixels.data()),
           rgb.pixels.size()});
      ++recording->frames;
    } catch (const std::exception &e) {
      if (recording->error.empty())
        recording->error = e.what();
      finish_recording();
    }
  };
  auto toggle_recording = [&](uint64_t id) {
    if (recording) {
      if (state.find("record_stopping")->truth())
        return;
      state.set("recording", Value::logical(false));
      state.set("record_stopping", Value::logical(true));
      state.set("playback_clock_reset", Value::logical(true));
      gui.update("record", "label", Value::string("Finishing recording..."));
      gui.update("record", "disabled", Value::logical(true));
      flush_gui();
      finish_recording();
      return;
    }
    try {
      auto job = std::make_shared<Recording>();
      job->client = id;
      job->width = int(number(options, "record_width"));
      job->height = int(number(options, "record_height"));
      job->fps = number(options, "record_fps") > 0
                     ? number(options, "record_fps")
                     : fps;
      job->fps = std::max(job->fps, 1e-6);
      if (job->width <= 0 || job->height <= 0)
        throw Error("ValueError",
                    "Recording dimensions must be positive, got " +
                        std::to_string(job->width) + "x" +
                        std::to_string(job->height) + ".");
      auto pattern =
          (std::filesystem::temp_directory_path() / "umr_viser_XXXXXX.mp4")
              .string();
      int fd = mkstemps(pattern.data(), 4);
      if (fd < 0)
        throw Error("OSError", "Cannot create recording temporary file");
      close(fd);
      job->path = pattern;
      job->filename = timestamp_name("umr_recording_", ".mp4");
      recording = job;
    } catch (const std::exception &e) {
      notify(id, "Recording failed", e.what(), false);
      return;
    }
    state.set("recording", Value::logical(true));
    state.set("record_stopping", Value::logical(false));
    state.set("playback_clock_reset", Value::logical(true));
    gui.update("record", "label", Value::string("Stop recording (Ctrl+V)"));
    gui.update("record", "color", parse_json("[51,122,184]"));
    flush_gui();
    capture_record();
    notify(id, "Recording started", "Press Ctrl+V again to stop and download.",
           true);
  };
  auto collect_recording = [&] {
    if (!finishing.valid() || finishing.wait_for(std::chrono::seconds(0)) !=
                                  std::future_status::ready)
      return;
    auto result = finishing.get();
    if (result.error.empty())
      download(recording->client, recording->filename, result.bytes);
    if (state.find("recording")->truth())
      state.set("playback_clock_reset", Value::logical(true));
    state.set("recording", Value::logical(false));
    state.set("record_stopping", Value::logical(false));
    recording.reset();
    gui.update("record", "label", Value::string("Record screen (Ctrl+V)"));
    gui.update("record", "color", {});
    gui.update("record", "disabled", Value::logical(false));
    flush_gui();
    if (!result.error.empty())
      std::cerr << "[RetargetVis][Viser][WARN] recording failed: "
                << result.error << '\n';
  };

  auto draw = [&](int64_t frame) {
    frame = std::clamp<int64_t>(frame, 0, q.size(0) - 1);
    set_frame(frame);
    state.set("frame", Value::integer(std::to_string(frame)));
    scene.update_bodies(data.get());
    flush_scene();
    auto values =
        prepare_viser_overlay_frame(model.get(), data.get(), overlays, frame);
    std::map<std::string, Array> fields(values.begin(), values.end());
    for (const std::string k : {"source", "robot", "ground"}) {
      if (!clouds.contains(k))
        continue;
      auto &cloud = clouds.at(k);
      auto p = fields.at(k + ".points");
      auto emit = [&](std::optional<ViserEnvelope> e) {
        if (e)
          delivery.broadcast.push(*e);
      };
      if (k == "ground" && p.shape[0] == 0) {
        emit(cloud->visible(false));
        continue;
      }
      emit(cloud->points(p));
      if (k == "ground") {
        emit(cloud->colors(fields.at(k + ".colors")));
        emit(cloud->visible(true));
      }
    }
    std::optional<ViserPoint> goal;
    if (all_mode || camera.mode == "fixed-robot-smpl-midpoint")
      goal = camera.initial_lookat;
    else if (camera.mode == "robot-smpl-midpoint") {
      auto offset = point(*options.find("source_slot_offset"));
      goal = ViserPoint{data->qpos[0] + .5 * offset[0],
                        data->qpos[1] + .5 * offset[1], 0};
    } else if (options.find("follow_root")->truth())
      goal = ViserPoint{data->qpos[0], data->qpos[1], data->qpos[2]};
    scene.pose("/world", camera.draw(goal, frame == 0), {1, 0, 0, 0});
    camera_commands();
    gui.update("frame", "value", Value::floating(frame));
    flush_scene();
    flush_gui();
    if (state.find("recording")->truth() &&
        !state.find("record_stopping")->truth())
      capture_record();
  };
  draw(0);
  auto handle_message = [&](uint64_t id, Value message) {
    auto type = message.find("type");
    if (!type || type->kind != Value::Kind::String)
      throw Error("KeyError", "Missing or invalid Viser message type");
    if (type->text == "ViewerCameraMessage") {
      for (auto key : {"position", "look_at", "up_direction"})
        point(required(message, key));
      auto &rotation = required(message, "wxyz");
      if (rotation.kind != Value::Kind::Array || rotation.items.size() != 4)
        throw Error("ValueError", "Camera quaternion requires 4 numbers");
      for (auto &x : rotation.items)
        number(x);
      for (auto key : {"fov", "near", "far", "image_height", "image_width"})
        number(required(message, key));
      bool first = !client_cameras.contains(id);
      client_cameras[id] = message;
      if (first)
        camera_client = id;
      if (camera_client == id) {
        camera.client_position = point(*message.find("position"));
        camera.client_lookat = point(*message.find("look_at"));
        camera.client_up = point(*message.find("up_direction"));
        if (auto q = message.find("wxyz"))
          for (int i = 0; i < 4; ++i)
            camera.client_wxyz[i] = number(q->items.at(i));
        if (first) {
          camera.initialize_client();
          camera_commands();
        }
      }
    } else if (type->text == "GuiUpdateMessage") {
      if (required(message, "uuid").kind != Value::Kind::String ||
          required(message, "updates").kind != Value::Kind::Object)
        throw Error("TypeError", "Invalid GUI update fields");
      std::string key;
      for (auto &[k, uuid] : gui.ids)
        if (uuid == message.find("uuid")->text)
          key = k;
      if (key.empty())
        return;
      auto updates = message.find("updates");
      auto value = updates ? updates->find("value") : nullptr;
      if (!value)
        throw Error("AssertionError", "GUI update requires value");
      Value echo;
      if (!gui.receive(key, *value, echo))
        return;
      if (echo.kind != Value::Kind::Null)
        delivery.broadcast.push({echo, {}, id, {}});
      if (!client_cameras.contains(id))
        return;
      int64_t frame = number(state, "frame");
      auto second = std::max<int64_t>(1, std::nearbyint(fps));
      if (key == "play") {
        state.set("playing", Value::logical(!state.find("playing")->truth()));
        gui.update("play", "label",
                   Value::string(state.find("playing")->truth()
                                     ? "Pause (Space)"
                                     : "Play (Space)"));
      } else if (key == "reset")
        draw(0);
      else if (key == "step_back")
        draw(frame - 1);
      else if (key == "step_forward")
        draw(frame + 1);
      else if (key == "seek_back")
        draw(frame - second);
      else if (key == "seek_forward")
        draw(frame + second);
      else if (key == "frame")
        draw(int64_t(number(*value)));
      else if (key == "speed")
        state.set("speed", Value::floating(number(*value)));
      else if (key == "loop")
        state.set("loop", Value::logical(value->truth()));
      else if (key == "camera") {
        if (client_cameras.contains(id)) {
          camera_client = id;
          auto &c = client_cameras.at(id);
          camera.client_position = point(*c.find("position"));
          camera.client_lookat = point(*c.find("look_at"));
          camera.client_up = point(*c.find("up_direction"));
          for (int i = 0; i < 4; ++i)
            camera.client_wxyz[i] = number(c.find("wxyz")->items.at(i));
        }
        camera.toggle_follow();
        gui.update("camera", "label",
                   Value::string(camera.follow ? "Fixed camera (F): ON"
                                               : "Fixed camera (F): OFF"));
        gui.update("camera", "color",
                   camera.follow ? parse_json("[51,122,184]") : Value{});
        flush_gui();
        draw(frame);
      } else if (key == "snapshot")
        snapshot(id);
      else if (key == "record")
        toggle_recording(id);
      flush_gui();
    }
  };
  ViserTransportCallbacks callbacks;
  callbacks.connected = [&](uint64_t id) {
    requests.connect(id);
    auto cursor = delivery.broadcast.replay_cursor();
    std::lock_guard lock(event_mutex);
    incoming.push_back({1, id, {}, cursor});
  };
  callbacks.disconnected = [&](uint64_t id) {
    requests.disconnect(id);
    std::lock_guard lock(event_mutex);
    incoming.push_back({2, id, {}, {}});
  };
  callbacks.message = [&](uint64_t id, Value message,
                          std::vector<WireBytes> buffers) {
    auto &type = required(message, "type");
    if (type.kind != Value::Kind::String)
      throw Error("TypeError", "Invalid Viser message type");
    if (type.text == "GetRenderResponseMessage") {
      auto &uuid = required(message, "render_uuid");
      auto &payload = required(message, "payload");
      if (uuid.kind != Value::Kind::String)
        throw Error("TypeError", "Invalid render UUID");
      auto &index = required(payload, "__binary_index");
      size_t i = std::stoull(index.text);
      if (i >= buffers.size())
        throw Error("IndexError", "Invalid render payload");
      requests.complete(id, uuid.text, std::move(buffers[i]));
      return;
    }
    // Keep malformed messages on the network callback's controlled-close path.
    if (type.text == "ViewerCameraMessage") {
      for (auto key : {"position", "look_at", "up_direction"})
        point(required(message, key));
      auto &rotation = required(message, "wxyz");
      if (rotation.kind != Value::Kind::Array || rotation.items.size() != 4)
        throw Error("ValueError", "Invalid camera quaternion");
      for (auto &x : rotation.items)
        number(x);
      for (auto key : {"fov", "near", "far", "image_height", "image_width"})
        number(required(message, key));
    } else if (type.text == "GuiUpdateMessage") {
      if (required(message, "uuid").kind != Value::Kind::String ||
          required(message, "updates").kind != Value::Kind::Object)
        throw Error("TypeError", "Invalid GUI update fields");
    }
    std::lock_guard lock(event_mutex);
    incoming.push_back({0, id, std::move(message), {}});
  };
  auto asset = root / "native/assets/viser-1.1.1";
  if (auto configured = std::getenv("UMR_VISER_CLIENT_ROOT"))
    asset = configured;
  if (!std::filesystem::is_regular_file(asset / "index.html"))
    throw Error("FileNotFoundError",
                "Missing bundled Viser client: " + asset.string());
  ViserTransport transport(options.find("viser_host")->text,
                           int(number(options, "viser_port")), asset,
                           callbacks);
  transport_ptr = &transport;
  struct WorkerCleanup {
    ViserRenderRequests &requests;
    std::vector<std::future<void>> &workers;
    ~WorkerCleanup() {
      requests.stop();
      for (auto &worker : workers)
        if (worker.valid())
          worker.wait();
    }
  } worker_cleanup{requests, snapshots};
  std::cout << "[RetargetVis][Viser] http://"
            << options.find("viser_host")->text << ":" << transport.port()
            << std::endl;
  if (auto path = std::getenv("UMR_VISER_TEST_PORT")) {
    std::ofstream out(path);
    out << transport.port();
  }
  auto timing = initial_viser_timing(now());
  int64_t iterations = 0, limit = 0;
  if (auto p = std::getenv("UMR_VISER_TEST_ITERATIONS"))
    limit = std::stoll(p);
  auto stop = std::getenv("UMR_VISER_TEST_STOP");
  while ((!limit || iterations < limit) &&
         (!stop || !std::filesystem::exists(stop)) && !viewer_interrupted) {
    double wait = .001;
    {
      std::unique_lock lock(mutex);
      active_state_lock = &lock;
      std::deque<Incoming> events;
      {
        std::lock_guard event_lock(event_mutex);
        events.swap(incoming);
      }
      for (auto &event : events) {
        if (event.kind == 1)
          delivery.connect(event.client, event.cursor);
        else if (event.kind == 2)
          delivery.disconnect(event.client);
        else
          try {
            handle_message(event.client, std::move(event.message));
          } catch (const std::exception &e) {
            std::cerr << "[Viser] message failed: " << e.what() << '\n';
            transport.close_client(event.client);
          }
      }
      collect_recording();
      auto tick = begin_viser_tick(state, timing, q.size(0), fps,
                                   options.find("rate_limit")->truth(), now());
      if (tick.stopped_playing)
        gui.update("play", "label", Value::string("Play (Space)"));
      if (tick.frame)
        draw(*tick.frame);
      end_viser_tick(timing, tick, now());
      flush_gui();
      delivery.pump(transport, now());
      if (tick.wait > 0)
        wait = std::min(tick.wait, .005);
      active_state_lock = nullptr;
    }
    std::this_thread::sleep_for(std::chrono::duration<double>(wait));
    ++iterations;
  }
  requests.stop();
  if (recording) {
    finish_recording();
    if (finishing.valid())
      finishing.wait();
    std::lock_guard lock(mutex);
    collect_recording();
  }
  transport.stop();
  for (auto &job : snapshots)
    job.get();
}
} // namespace umr
