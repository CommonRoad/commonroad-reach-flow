#pragma once

#include <pybind11/pybind11.h>

namespace py = pybind11;

void export_driving_corridor(py::module &module);
