// Copyright 2026 OpenArmX. Licensed under the Apache License, Version 2.0.
#pragma once
#include <array>
#include <vector>

namespace openflex_mppi_critics::execution
{
using Command = std::array<double, 3>;
// Counterfactual output of each candidate after runtime limits and the same
// head filter as the optimizer. Valid only during the synchronous score call.
struct Context {std::vector<Command> commands;};
const Context * current();
class Scope
{
public:
  explicit Scope(const Context & context);
  ~Scope();
  Scope(const Scope &) = delete;
  Scope & operator=(const Scope &) = delete;
private:
  const Context * previous_;
};
}
