#pragma once

constexpr double STEP = 0.0005; // 2000 steps per second
constexpr float DT = static_cast<float>(STEP);

constexpr float GRAVITY = 9.81f;
constexpr float TAU = 6.28318531f;

constexpr float MIN_LENGTH = 0.0001f;  // Shorter beams are skipped
constexpr float PUSH_OUT_SPEED = 1.0f; // How fast a sunken node is pushed out
constexpr float PUSH_OUT_SHARE = 0.2f; // How much overlap is fixed each tick

constexpr float BODY_PUSH_SPEED = 3.0f; // Fastest push apart
constexpr float BODY_KEPT_SPEED = 0.3f;
constexpr float BODY_RECOVER = 0.1f; // Fix 10% of overlap per step

constexpr int HELD_ROUNDS = 8;      // Most pushes on a resting body
constexpr float HELD_DONE = 0.001f; // Stop once a push changes less than this

constexpr float ROLLING = 0.05f;   // Rolling resistance
constexpr float ROLL_SPEED = 1.0f; // Faster nodes are sliding
constexpr float FADE_SPEED = 0.1f; // Resistance weakens below this speed
constexpr int ROLL_STEPS = 8;      // Steps between measuring pieces

constexpr float SLEEP_SPEED = 0.1f;  // Nodes slower than this are still
constexpr float SLEEP_CREEP = 0.02f; // Creeping further than this isn't still
constexpr double SLEEP_AFTER = 10.0; // Seconds still before sleeping
