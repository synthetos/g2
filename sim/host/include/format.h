// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
#ifndef SIM_FORMAT_H
#define SIM_FORMAT_H
#include <string>
namespace trace {
void put_string(std::string &, const char *);
void put_float(std::string &, float);
std::string function_name(const void *);
std::string data_name(const void *);
}
#endif
