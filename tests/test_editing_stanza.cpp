// test_editing_stanza.cpp -- the spade::editing target: engine/editing/ is a header root a test reaches through the target, as "editing/<header>.hpp".
// Interface's gizmo move (B1) deletes engine/editing/placeholder.hpp and this file with it: their own tests then reach the target.
//
//   EditingStanza.TheHeaderRootIsEngineEditingAndTheNamespaceIsSpadeEditing   "editing/placeholder.hpp" resolves through spade::editing
#include <gtest/gtest.h>

#include "editing/placeholder.hpp"

TEST(EditingStanza, TheHeaderRootIsEngineEditingAndTheNamespaceIsSpadeEditing) {
    EXPECT_EQ(spade::editing::kPlaceholder, 1);
}
