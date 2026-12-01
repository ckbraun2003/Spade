// editing/keymap_reader.hpp -- the keymap's text reader (builder spec 4a, the editor's parse): the one compiled piece beside the
// header-only module (spade::editing_reader links it; spade::editing alone stays header-only, so a host that has its own reader,
// KAT's editor, takes only the headers).
//
// A keymap file is JSON, and JSON is valid YAML 1.2, so ONE reader serves both: yaml-cpp reads the text and this turns the tree
// into the module's neutral Value. A hand-written YAML keymap (no quotes, a block layout) reads too. What the reader keeps that a
// naive conversion loses, because the validator (keymap.hpp load()) cannot see it afterwards:
//   - a map keeps its entries in file order and a REPEATED key stays twice, so load() can refuse it by name;
//   - a quoted scalar is text ("true" and "3" stay strings); a plain scalar is a bool only for true and false (YAML 1.2: yes and
//     no are words), a number only for a whole JSON number, null for null, ~ and nothing, and text otherwise (0x10 is text).
// What it refuses, with the line and column where the text has one ("keymap file: line 3, column 7: <what yaml-cpp says>"): text
// that is not JSON or YAML, a file with nothing in it, more than one document, a key that is not text, nesting past 64, and a
// file that would expand to more than 100000 entries (an anchor and its aliases can make a few characters stand for a tree of
// millions; the count is taken as the tree is built, so that cannot eat the memory). A leading UTF-8 byte order mark is skipped.
#pragma once

#include <string_view>

#include "core/error.hpp"
#include "editing/keymap.hpp"

namespace spade::editing::keymap {

[[nodiscard]] Result<Value> read_text(std::string_view text);

}  // namespace spade::editing::keymap
