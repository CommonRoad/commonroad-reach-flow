#include "test_hello.hpp"

#include "cr_reach_flow/collision_checker/collision_checker_factory.hpp"
#include "cr_reach_flow/executors/reach_executor.hpp"
#include "cr_reach_flow/hello.hpp"
#include "cr_reach_flow/initializers/base_set/cartesian_uncertainty_initializer.hpp"
#include "cr_reach_flow/layers/meta/sequential.hpp"
#include "cr_reach_flow/layers/propagation/point_mass_propagator.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"
#include "cr_reach_flow/suites/reach_suite_factory.hpp"

#include <iostream>

TEST_F(HelloTest, Substring) {
    auto str = reach_flow::hello();
    EXPECT_TRUE(str.find(substr) != std::string::npos);
}

TEST_F(HelloTest, Annotated) {
    reach_flow::Labeled ll{42};
    reach_flow::UnLabeled ul{42};

    reach_flow::use_annotated(ll);
    // This does not compile
    // reach_flow::use_annotated(ul);
}

TEST_F(HelloTest, Propagate) {
    auto prop =
        std::make_unique<reach_flow::layers::propagation::PointMassPropagator<reach_flow::nodes::SemanticReachNode>>();
    auto prop2 =
        std::make_unique<reach_flow::layers::propagation::PointMassPropagator<reach_flow::nodes::SemanticReachNode>>();
    auto layers = std::vector<std::shared_ptr<reach_flow::layers::Layer<reach_flow::nodes::SemanticReachNode>>>{};
    layers.emplace_back(std::move(prop));
    layers.emplace_back(std::move(prop2));
    std::unique_ptr<reach_flow::layers::Layer<reach_flow::nodes::SemanticReachNode>> layer =
        std::make_unique<reach_flow::layers::meta::Sequential<reach_flow::nodes::SemanticReachNode>>(std::move(layers));

    auto init = std::make_unique<
        reach_flow::initializers::base_set::CartesianUncertaintyInitializer<reach_flow::nodes::SemanticReachNode>>(1);

    reach_flow::executors::ReachExecutor<reach_flow::nodes::SemanticReachNode> rs{std::move(init), std::move(layer)};

    rs.initialize(State{0, 0, 0, 0, 0, 0});
    rs.compute(1, 4);
    for (int i = 1; i < 4; ++i) {
        ASSERT_EQ(rs.get_reach_graph().get_nodes_at_step(i).size(), 1);
        auto node = rs.get_reach_graph().get_nodes_at_step(i)[0];
        const auto &[a, b, c, d] = node->get_set().position_rectangle();
        std::cout << a << ", " << b << ", " << c << ", " << d << std::endl;
        //        std::cout << node->get_parent_ids() << std::endl;
    }
}

TEST_F(HelloTest, CollisionReachExecutor) {
    auto cc = reach_flow::collision_checker::CollisionCheckerFactory{0.2}.create_cartesian_collision_checker({}, {});
    auto rs = reach_flow::executors::ReachExecutor{
        reach_flow::suites::ReachSuiteFactory::make_cartesian_collision_reach_suite(
            0.1, reach_flow::layers::propagation::PointMassParameters{}, cc, 1)};
    rs.initialize(State{0, 0, 0, 0, 0, 0});
    rs.compute(1, 4);
    for (int i = 1; i < 4; ++i) {
        ASSERT_EQ(rs.get_reach_graph().get_nodes_at_step(i).size(), 1);
        auto node = rs.get_reach_graph().get_nodes_at_step(i)[0];
        const auto &[a, b, c, d] = node->get_set().position_rectangle();
        std::cout << a << ", " << b << ", " << c << ", " << d << std::endl;
        //        std::cout << node->get_parent_ids()[0] << std::endl;
    }
}
