#include "test_trap_state_cost.hpp"

#include "test_time_step_cost.hpp"

using namespace reach_flow::driving_corridor::cost_functions::connected_component;

TrapStateCostTest::TrapStateCostTest()
    : automaton(std::make_shared<reach_flow::model_checking::FiniteAutomaton>(
          std::vector<std::string>{"F a & G b", "F b & G a"}, true)),
      trap_state_cost(automaton, final_time_step) {
    reach_nodes.node11->set_current_automaton_states({zero_trapped_zero_accepting});
    reach_nodes.node12->set_current_automaton_states({one_trapped});
    reach_nodes.node13->set_current_automaton_states({zero_trapped_two_accepting});
    reach_nodes.node2->set_current_automaton_states({zero_trapped_zero_accepting, one_trapped});
    reach_nodes.node3->set_current_automaton_states({one_trapped, two_trapped});
}

void TrapStateCostTest::SetUp() {
    ASSERT_EQ(automaton->num_trapped(zero_trapped_zero_accepting), 0);
    ASSERT_EQ(automaton->num_trapped(zero_trapped_two_accepting), 0);
    ASSERT_EQ(automaton->num_trapped(one_trapped), 1);
    ASSERT_EQ(automaton->num_trapped(two_trapped), 2);

    ASSERT_EQ(automaton->num_accepting(zero_trapped_zero_accepting), 0);
    ASSERT_EQ(automaton->num_accepting(zero_trapped_two_accepting), 2);
}

TEST_F(TrapStateCostTest, ComputeCost) {
    // For steps before the final time step, we consider only the trap state count
    ASSERT_LT(0, final_time_step);
    const auto cost11 = trap_state_cost.compute_cost({reach_nodes.node11}, 0);
    EXPECT_EQ(cost11, 0);
    const auto cost12 = trap_state_cost.compute_cost({reach_nodes.node12}, 0);
    EXPECT_EQ(cost12, 1);
    const auto cost13 = trap_state_cost.compute_cost({reach_nodes.node13}, 0);
    EXPECT_EQ(cost13, 0);
    // The cost is always the minimum of the trap state counts
    const auto cost2 = trap_state_cost.compute_cost({reach_nodes.node2}, 0);
    EXPECT_EQ(cost2, 0);
    const auto cost3 = trap_state_cost.compute_cost({reach_nodes.node3}, 0);
    EXPECT_EQ(cost3, 1);

    // For the final time step, all non-accepting states count as trapped
    const auto cost11_final = trap_state_cost.compute_cost({reach_nodes.node11}, final_time_step);
    EXPECT_EQ(cost11_final, 2);
    const auto cost13_final = trap_state_cost.compute_cost({reach_nodes.node13}, final_time_step);
    EXPECT_EQ(cost13_final, 0);
}
