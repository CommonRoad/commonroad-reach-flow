#include "test_segment_tree.hpp"

#include <gmock/gmock.h>

using testing::Pointee;
using testing::UnorderedElementsAre;
using namespace reach_flow::layers::repartition::helper;

void SegmentTreeTest::SetUp() {
    counter_tree = CounterSegmentTree(0, 20);
    toggle_tree = ToggleSegmentTree(0, 20);
}

TEST_F(SegmentTreeTest, CounterActivateJoint) {
    counter_tree.activate(0, 10);
    counter_tree.activate(5, 15);
    EXPECT_THAT(counter_tree.get_active_nodes(),
                UnorderedElementsAre(Pointee(CounterTreeNode(0, 10)), Pointee(CounterTreeNode(10, 15))));
}

TEST_F(SegmentTreeTest, CounterActivateDisjoint) {
    counter_tree.activate(0, 5);
    counter_tree.activate(15, 20);
    ASSERT_THAT(counter_tree.get_active_nodes(),
                UnorderedElementsAre(Pointee(CounterTreeNode(0, 5)), Pointee(CounterTreeNode(15, 20))));

    counter_tree.activate(5, 15);
    ASSERT_THAT(counter_tree.get_active_nodes(), UnorderedElementsAre(Pointee(CounterTreeNode(0, 20))));
}

TEST_F(SegmentTreeTest, CounterDeactivate) {
    counter_tree.activate(0, 10);
    counter_tree.activate(5, 15);
    counter_tree.deactivate(5, 15);
    counter_tree.deactivate(0, 10);

    EXPECT_TRUE(counter_tree.get_active_nodes().empty());
}

TEST_F(SegmentTreeTest, CounterCounting) {
    // Activate twice
    counter_tree.activate(0, 10);
    counter_tree.activate(0, 10);
    ASSERT_THAT(counter_tree.get_active_nodes(), UnorderedElementsAre(Pointee(CounterTreeNode(0, 10))));

    // After first deactivation, the node is still active
    counter_tree.deactivate(0, 10);
    ASSERT_THAT(counter_tree.get_active_nodes(), UnorderedElementsAre(Pointee(CounterTreeNode(0, 10))));

    // After second deactivation, the node is inactive
    counter_tree.deactivate(0, 10);
    ASSERT_TRUE(counter_tree.get_active_nodes().empty());
}

TEST_F(SegmentTreeTest, ToggleJoint) {
    toggle_tree.toggle(0, 10);
    toggle_tree.toggle(5, 15); // This deactivates the interval [5, 10]
    EXPECT_THAT(toggle_tree.get_active_nodes(),
                UnorderedElementsAre(Pointee(ToggleTreeNode(0, 5)), Pointee(ToggleTreeNode(10, 15))));
}

TEST_F(SegmentTreeTest, ToggleDisjoint) {
    toggle_tree.toggle(0, 5);
    toggle_tree.toggle(15, 20);
    ASSERT_THAT(toggle_tree.get_active_nodes(),
                UnorderedElementsAre(Pointee(ToggleTreeNode(0, 5)), Pointee(ToggleTreeNode(15, 20))));

    toggle_tree.toggle(5, 15);
    ASSERT_THAT(toggle_tree.get_active_nodes(), UnorderedElementsAre(Pointee(ToggleTreeNode(0, 20))));
}

TEST_F(SegmentTreeTest, ToggleToggle) {
    toggle_tree.toggle(0, 10);
    toggle_tree.toggle(5, 15);
    toggle_tree.toggle(5, 15);
    toggle_tree.toggle(0, 10);

    EXPECT_TRUE(toggle_tree.get_active_nodes().empty());
}
