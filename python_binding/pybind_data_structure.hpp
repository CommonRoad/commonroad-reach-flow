#pragma once

#include <pybind11/pybind11.h>

namespace py = pybind11;

void export_data_structure(py::module &module);
