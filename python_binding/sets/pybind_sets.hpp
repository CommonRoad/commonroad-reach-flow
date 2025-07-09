#pragma once

#include <nanobind/nanobind.h>

void export_sets(nanobind::module_ &module);

void export_rectangle(const nanobind::module_ &module);

void export_polygon(const nanobind::module_ &module);

void export_base_set(const nanobind::module_ &module);
