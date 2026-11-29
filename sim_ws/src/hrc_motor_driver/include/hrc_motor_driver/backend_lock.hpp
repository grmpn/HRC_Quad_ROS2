#pragma once
#include <cstdlib>
#include <fcntl.h>
#include <stdexcept>
#include <string>
#include <sys/file.h>
#include <unistd.h>

namespace hrc {
// Same per-host/user/domain lock as the Python simulator. Hold for process lifetime.
class BackendLock {
 public:
  BackendLock() {
    const char *domain = std::getenv("ROS_DOMAIN_ID");
    const std::string path = "/tmp/hrc-backend-" + std::to_string(getuid()) + "-" +
                             (domain ? domain : "0") + ".lock";
    fd_ = open(path.c_str(), O_CREAT | O_RDWR, 0600);
    if (fd_ < 0 || flock(fd_, LOCK_EX | LOCK_NB) != 0) {
      if (fd_ >= 0) close(fd_);
      throw std::runtime_error("Another HRC backend owns this ROS domain or lock unavailable");
    }
  }
  ~BackendLock() { close(fd_); }
  BackendLock(const BackendLock &) = delete;
  BackendLock &operator=(const BackendLock &) = delete;
 private:
  int fd_ = -1;
};
}  // namespace hrc
