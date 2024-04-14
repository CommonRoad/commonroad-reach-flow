#include "test_hello.hpp"

#include "cr_reach_flow/hello.hpp"

void HelloTest::SetUp() {
    substr = "Hello";
}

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
