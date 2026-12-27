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
