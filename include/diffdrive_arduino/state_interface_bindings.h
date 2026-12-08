#pragma once

#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"

// Lyrical handles own their storage. Copy hardware values into the same handles
// exported to controllers, rather than relying on the removed double* constructor.
class StateInterfaceBindings
{
public:
  void clear() { entries_.clear(); }

  hardware_interface::StateInterface::ConstSharedPtr add(
    const std::string & name, const char * interface, const double * source)
  {
    auto handle = std::make_shared<hardware_interface::StateInterface>(name, interface);
    entries_.push_back({handle, source});
    (void)handle->set_value(*source);
    return handle;
  }

  void update()
  {
    for (const auto & entry : entries_) {
      (void)entry.handle->set_value(*entry.source);
    }
  }

private:
  struct Entry
  {
    hardware_interface::StateInterface::SharedPtr handle;
    const double * source;
  };
  std::vector<Entry> entries_;
};
