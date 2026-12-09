#pragma once
#include <deque>

namespace lite3_vision
{
// "seen in at least n of the last m frames"
class Confirmer
{
public:
  Confirmer(int n, int m) : n_(n), m_(m) {}
  bool update(bool seen);

private:
  int n_, m_;
  std::deque<bool> hist_;
};
}  // namespace lite3_vision
