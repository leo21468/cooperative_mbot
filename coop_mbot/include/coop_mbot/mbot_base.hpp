#pragma once

#include <functional>
#include <memory>

namespace coop_mbot {

struct Pose2D {
    float x{};
    float y{};
    float theta{};
};

struct Twist2D {
    float vx{};
    float vy{};
    float wz{};
};

class MBotBase {
   public:
    MBotBase() = default;
    virtual ~MBotBase() = default;

    virtual void set_callback(std::function<void(const Pose2D &)> on_pose) = 0;
    virtual bool ok() const = 0;
    virtual void spin() = 0;
    virtual void drive(const Twist2D &cmd) const = 0;
    virtual void drive_to(const Pose2D &cmd) const = 0;
};

}  // namespace coop_mbot