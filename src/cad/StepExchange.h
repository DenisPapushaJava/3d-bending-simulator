#pragma once

#include <mutex>
#include <stop_token>
#include <string>

class TopoDS_Shape;

namespace bending::cad {
// OCCT 7.6 exchanges STEP data through shared internals.
std::mutex &stepExchangeMutex();
[[nodiscard]] std::string writeStepSolid(const TopoDS_Shape &, std::stop_token);
} // namespace bending::cad
