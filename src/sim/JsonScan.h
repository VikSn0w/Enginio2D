#pragma once
#include <fstream>
#include <string>

// Minimal JSON, hand written because every schema in this project (designs,
// exercises, bindings, settings) is flat and adding a library to emit a few
// dozen numbers would be the larger cost. Everything is a number, a bool, one
// string and one array, which is a small enough grammar to read back with a
// scanner rather than a parser. Shared here so every file format in the
// project reads back with the exact same rules instead of each reinventing
// a slightly different one.
namespace sim {

void jsonKey(std::ofstream& out, const char* key);
std::string jsonEscape(const std::string& s);

// Pull the raw text of a value out of a JSON object: everything after "key":
// up to the comma that ends it, brackets respected. Strips surrounding quotes
// from string values.
bool jsonValue(const std::string& src, const std::string& key, std::string& out);

} // namespace sim
