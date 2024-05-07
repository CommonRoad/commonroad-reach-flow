#include "test_hello.hpp"

#include "cr_reach_flow/collision_checker/collision_checker_factory.hpp"
#include "cr_reach_flow/executors/reach_set.hpp"
#include "cr_reach_flow/executors/semantic_reach_set.hpp"
#include "cr_reach_flow/hello.hpp"
#include "cr_reach_flow/layers/meta/sequential.hpp"
#include "cr_reach_flow/layers/propagation/point_mass_propagator.hpp"

#include <iostream>

void HelloTest::SetUp() { substr = "Hello"; }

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
    auto layers = std::vector<std::unique_ptr<reach_flow::layers::Layer<reach_flow::nodes::SemanticReachNode>>>{};
    layers.emplace_back(std::move(prop));
    layers.emplace_back(std::move(prop2));
    std::unique_ptr<reach_flow::layers::Layer<reach_flow::nodes::SemanticReachNode>> layer =
        std::make_unique<reach_flow::layers::meta::Sequential<reach_flow::nodes::SemanticReachNode>>(std::move(layers));
    reach_flow::executors::ReachSet rs{std::move(layer)};
    auto initial_sets = std::vector<std::shared_ptr<reach_flow::nodes::SemanticReachNode>>{};
    initial_sets.emplace_back(std::make_shared<reach_flow::nodes::SemanticReachNode>(
        reach_flow::sets::BaseSet{reach_flow::sets::Polygon{0, 0, 1, 1}, reach_flow::sets::Polygon{0, 0, 1, 1}}));
    rs.set_nodes(0, std::move(initial_sets));
    rs.compute(1, 4);
    for (int i = 1; i < 4; ++i) {
        ASSERT_EQ(rs.get_nodes(i).size(), 1);
        auto node = rs.get_nodes(i)[0];
        const auto &[a, b, c, d] = node->get_set().position_rectangle();
        std::cout << a << ", " << b << ", " << c << ", " << d << std::endl;
        //        std::cout << node->get_parent_ids() << std::endl;
    }
}

TEST_F(HelloTest, SemanticReachSet) {
    auto cc = reach_flow::collision_checker::CollisionCheckerFactory{0.2}.create_cartesian_collision_checker({}, {});
    auto rs = reach_flow::executors::SemanticReachSet{0.1, reach_flow::layers::propagation::PointMassParameters{}, cc};
    auto initial_sets = std::vector<std::shared_ptr<reach_flow::nodes::SemanticReachNode>>{};
    initial_sets.emplace_back(std::make_shared<reach_flow::nodes::SemanticReachNode>(
        reach_flow::sets::BaseSet{reach_flow::sets::Polygon{0, 0, 1, 1}, reach_flow::sets::Polygon{0, 0, 1, 1}}));
    rs.set_nodes(0, std::move(initial_sets));
    rs.compute(1, 4);
    for (int i = 1; i < 4; ++i) {
        ASSERT_EQ(rs.get_nodes(i).size(), 1);
        auto node = rs.get_nodes(i)[0];
        const auto &[a, b, c, d] = node->get_set().position_rectangle();
        std::cout << a << ", " << b << ", " << c << ", " << d << std::endl;
        //        std::cout << node->get_parent_ids()[0] << std::endl;
    }
}
