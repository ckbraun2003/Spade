// BLD-308 selection_box: the editor draws a wire box around the selected asset (sandbox/editor_selection_box.hpp), display-free. The
// box is the asset's own collider extent at its scale, turned as the asset is turned (an oriented box, not a sphere around it), padded
// to a small named minimum when a side is flat, and drawn with Rendering's selection_box_lines (12 edges, cut at the near plane).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "editor_test_support.hpp"
#include "../sandbox/editor_selection_box.hpp"
#include "../sandbox/orbit_camera.hpp"
#include "../sandbox/screen_ray.hpp"

namespace {

namespace ed = spade::sandbox::editor;
using ed::Selection;

constexpr uint32_t kW = 800;
constexpr uint32_t kH = 600;
const glm::vec3 kAt(1.0f, 0.5f, -0.5f);

[[nodiscard]] spade::render::Camera camera() {
    spade::sandbox::OrbitCamera c;
    c.target = kAt;
    c.distance = 5.0f;
    c.yaw = 0.6f;
    return c.to_render_camera();
}

[[nodiscard]] spade::scene::SceneDesc scene_with(glm::vec3 position, float scale = 1.0f, glm::quat rotation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f)) {
    spade::scene::SceneDesc s = ed::test::with_asset(spade::scene::SceneDesc{}, "crate");
    s.assets[0].pose.position = position;
    s.assets[0].pose.scale = scale;
    s.assets[0].pose.rotation = rotation;
    return s;
}

[[nodiscard]] Selection object(std::string name) { return Selection{Selection::Kind::object, std::move(name)}; }

struct Extent {
    glm::vec2 lo{1e9f};
    glm::vec2 hi{-1e9f};
    [[nodiscard]] glm::vec2 size() const { return hi - lo; }
};

[[nodiscard]] Extent extent_of(const std::vector<ed::GizmoLine>& lines) {
    Extent e;
    for (const ed::GizmoLine& l : lines) {
        for (const glm::vec2 p : {l.a, l.b}) {
            e.lo = glm::min(e.lo, p);
            e.hi = glm::max(e.hi, p);
        }
    }
    return e;
}

[[nodiscard]] bool same_rotation(glm::quat a, glm::quat b) { return std::abs(glm::dot(a, b)) > 1.0f - 1e-5f; }

}  // namespace

TEST(EditorSelectionBox, AnAssetIsSurroundedByTwelveEdgesInTheSelectionColour) {
    const spade::scene::SceneDesc s = scene_with(kAt);
    const std::vector<ed::GizmoLine> lines = ed::selection_box_lines(s, object("crate"), camera(), kW, kH);
    ASSERT_EQ(lines.size(), 12u);
    for (const ed::GizmoLine& l : lines) {
        EXPECT_EQ(l.axis, ed::kSelectionLine);
        EXPECT_FALSE(l.hot);
    }
    // the box surrounds the asset's centre on the screen
    const std::optional<glm::vec2> centre = ed::project(camera(), kAt, kW, kH);
    ASSERT_TRUE(centre.has_value());
    const Extent e = extent_of(lines);
    EXPECT_LT(e.lo.x, centre->x);
    EXPECT_GT(e.hi.x, centre->x);
    EXPECT_LT(e.lo.y, centre->y);
    EXPECT_GT(e.hi.y, centre->y);
}

TEST(EditorSelectionBox, TheBoxIsTheColliderAtTheAssetsScaleAndTurn) {
    const glm::quat turn = glm::angleAxis(0.7f, glm::normalize(glm::vec3(0.0f, 1.0f, 0.3f)));
    const spade::scene::SceneDesc s = scene_with(kAt, 2.0f, turn);
    const std::optional<spade::render::ViewBox> box = ed::selection_view_box(s, object("crate"));
    ASSERT_TRUE(box.has_value());
    EXPECT_EQ(box->centre, kAt);
    EXPECT_EQ(box->half, glm::vec3(1.0f)) << "the unit box's 0.5 half extent at scale 2";
    EXPECT_TRUE(same_rotation(box->orientation, turn)) << "turned as the asset is turned, not a sphere around it";
}

TEST(EditorSelectionBox, TheBoxGrowsOnTheScreenWithTheScale) {
    const std::vector<ed::GizmoLine> one = ed::selection_box_lines(scene_with(kAt, 1.0f), object("crate"), camera(), kW, kH);
    const std::vector<ed::GizmoLine> two = ed::selection_box_lines(scene_with(kAt, 2.0f), object("crate"), camera(), kW, kH);
    ASSERT_EQ(one.size(), 12u);
    ASSERT_EQ(two.size(), 12u);
    EXPECT_GT(extent_of(two).size().x, 1.5f * extent_of(one).size().x);
    EXPECT_GT(extent_of(two).size().y, 1.5f * extent_of(one).size().y);
}

TEST(EditorSelectionBox, AFlatColliderIsPaddedToTheNamedMinimum) {
    spade::scene::SceneDesc s = scene_with(kAt);
    s.assets[0].collider.nodes[0].params = glm::vec4(0.5f, 0.0f, 0.5f, 0.0f);  // a plate: no thickness
    const std::optional<spade::render::ViewBox> box = ed::selection_view_box(s, object("crate"));
    ASSERT_TRUE(box.has_value());
    EXPECT_EQ(box->half.y, ed::kMinSelectionHalf);
    EXPECT_EQ(box->half.x, 0.5f);
    EXPECT_EQ(ed::selection_box_lines(s, object("crate"), camera(), kW, kH).size(), 12u) << "the renderer would refuse a zero half extent";
}

TEST(EditorSelectionBox, OnlyAnAssetHasABox) {
    const spade::scene::SceneDesc s = scene_with(kAt);
    EXPECT_FALSE(ed::selection_view_box(s, Selection{}).has_value());
    EXPECT_FALSE(ed::selection_view_box(s, Selection{Selection::Kind::scene, ""}).has_value());
    EXPECT_FALSE(ed::selection_view_box(s, Selection{Selection::Kind::world, ""}).has_value());
    EXPECT_FALSE(ed::selection_view_box(s, object("ghost")).has_value()) << "a name the scene does not have";
    EXPECT_TRUE(ed::selection_box_lines(s, object("ghost"), camera(), kW, kH).empty());
}

TEST(EditorSelectionBox, AnAssetBehindTheCameraDrawsNothing) {
    const spade::render::Camera cam = camera();
    const spade::sandbox::Ray forward = spade::sandbox::ray_from_screen(cam, 0.5f * kW, 0.5f * kH, kW, kH);
    const glm::vec3 behind = cam.position - 4.0f * forward.direction;
    EXPECT_TRUE(ed::selection_box_lines(scene_with(behind), object("crate"), cam, kW, kH).empty());
}
