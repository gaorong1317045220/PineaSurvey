// Lightweight stub for unused TrackDescriptor (PineCam uses TrackKLT exclusively)
#include "track/TrackDescriptor.h"
#include <stdexcept>

namespace ov_core {
void TrackDescriptor::feed_new_camera(const CameraData &) {
  throw std::runtime_error("TrackDescriptor disabled on PineCam (use_klt: true)");
}
} // namespace ov_core
