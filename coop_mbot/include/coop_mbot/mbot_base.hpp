#pragma once

#include <functional>
#include <memory>

struct pose {
    float x;
    float y;
    float theta;
};

struct twist {
    float vx;
    float vy;
    float wz;
};

class MBotBase {
   public:
    MBotBase() = default;
    virtual ~MBotBase() = default;

    virtual void set_callback(std::function<void(const pose &)> on_pose) = 0;
    virtual bool ok() const = 0;
    virtual void spin() = 0;
    virtual void drive(const twist &cmd) const = 0;
    virtual void drive_to(const pose &cmd) const = 0;
};