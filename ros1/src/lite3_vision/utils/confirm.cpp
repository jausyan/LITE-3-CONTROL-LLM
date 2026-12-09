#include "lite3_vision/confirm.hpp"

#include <algorithm>

namespace lite3_vision
{
bool Confirmer::update(bool seen)
{
  hist_.push_back(seen);
  while (static_cast<int>(hist_.size()) > m_) {hist_.pop_front();}
  return std::count(hist_.begin(), hist_.end(), true) >= n_;
}
}  // namespace lite3_vision
