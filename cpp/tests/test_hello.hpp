#pragma once

#include <gtest/gtest.h>

class HelloTest : public testing::Test {
  private:
    void SetUp() override;

  protected:
    std::string substr;
};
