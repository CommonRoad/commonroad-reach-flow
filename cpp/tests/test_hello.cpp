#include "test_hello.hpp"

#include "cr_reach_flow/hello.hpp"

void HelloTest::SetUp() {
    substr = "Hello";
}

TEST_F(HelloTest, Substring) {
    auto str = reach_flow::hello();
    EXPECT_TRUE(str.find(substr) != std::string::npos);
}
