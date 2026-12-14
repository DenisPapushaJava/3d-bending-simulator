#pragma once

#include <mutex>

namespace bending::cad {
// OCCT 7.6 exchanges STEP data through shared internals.
std::mutex &stepExchangeMutex();
} // namespace bending::cad
