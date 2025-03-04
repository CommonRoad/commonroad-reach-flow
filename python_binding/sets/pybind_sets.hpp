#pragma once

#include <pybind11/pybind11.h>

namespace py = pybind11;

void export_sets(py::module &module);

void export_rectangle(py::module &module);

void export_polygon(py::module &module);

void export_base_set(py::module &module);
