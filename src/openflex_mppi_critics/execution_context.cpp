#include "openflex_mppi_critics/execution_context.hpp"
namespace openflex_mppi_critics::execution
{
namespace {thread_local const Context * active = nullptr;}
const Context * current() {return active;}
Scope::Scope(const Context & context) : previous_(active) {active = &context;}
Scope::~Scope() {active = previous_;}
}
