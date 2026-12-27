#pragma once
#include <vector>
#include <string>
#include <memory>
class Bridge {
public:
  Bridge(const std::string &name);
  ~Bridge();
  std::vector<double> step(const std::vector<double>& packet);
  void reset();
  struct Impl;
  std::unique_ptr<Impl> p;
};

// pitch, pitch rate, speed, distance, policy, body Z rate, differential encoder angle
constexpr size_t NIN=7;
// common, margin, warning, intervention, left, right, mismatch, left gain, right gain,
// limited, heading estimate, effective tilt offset, offset rate, weak-drive weight,
// recovery correction and integral trim
constexpr size_t NOUT=16;
struct Controls {
    struct Impl;
    std::unique_ptr<Impl> p;
    Controls();
    ~Controls();
    void reset();
    void apply(size_t j,const double *s,std::vector<double>& a);
};
