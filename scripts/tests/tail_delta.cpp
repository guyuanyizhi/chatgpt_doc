#include "cartographer/mapping/internal/2d/tail_delta.h"
#include <cassert>
int main() {
  using cartographer::mapping::CompareSubmapPair;
  using cartographer::transform::Rigid2d;
  const Rigid2d a({2., 3.}, 3.13), b({5., 1.}, -3.13), shift({20., -4.}, 1.2);
  const auto common = CompareSubmapPair(a,b,shift*a,shift*b);
  assert(common.meters < 1e-9 && common.degrees < 1e-9 && !common.warning());
  const auto moved = CompareSubmapPair(a,b,a,b*Rigid2d({.10,0.},0.));
  assert(moved.warning() && !moved.severe());
  assert(CompareSubmapPair(a,b,a,b*Rigid2d({.16,0.},0.)).severe());
  assert(CompareSubmapPair(a,b,a,b*Rigid2d({0.,0.},.06)).severe());
  assert(!CompareSubmapPair(a,b,a,b*Rigid2d({0.,0.},-.03)).warning());
}
