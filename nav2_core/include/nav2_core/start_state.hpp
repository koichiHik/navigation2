#pragma once
namespace nav2_core {
// Diagnostic only: never changes collision checking or planner control flow.
enum class StartState {Unchecked, Valid, Invalid};
}
