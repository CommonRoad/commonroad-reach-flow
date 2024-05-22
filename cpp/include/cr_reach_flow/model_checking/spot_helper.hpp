#pragma once

#include "cr_reach_flow/model_checking/minterm.hpp"

#include <spot/tl/formula.hh>

namespace reach_flow::model_checking::spot_helper {
/**
 * Find all conjuncts of a formula.
 *
 * @param formula The spot formula.
 * @return A vector of all conjuncts of the formula.
 */
std::vector<spot::formula> conjuncts(const spot::formula &formula);

/**
 * Find all disjuncts of a formula.
 *
 * @param formula The spot formula.
 * @return A vector of all disjuncts of the formula.
 */
std::vector<spot::formula> disjuncts(const spot::formula &formula);

/**
 * Extract the atomic proposition from a (negated) literal.
 *
 * @param literal Formula that is either a literal or a negated literal
 * @return Name of the atomic proposition and whether it is negated or not
 * @throws std::invalid_argument if the formula is not a literal or a negated literal
 */
Literal extract_atomic_proposition(const spot::formula &literal);

/**
 * Extract the minterms from a spot formula in DNF.
 *
 * The formula is true iff at least one minterm is satisfied.
 * A minterm is a list of possibly negated atomic propositions.
 * It is satisfied iff all its atomic propositions hold.
 *
 * @param formula A spot formula in disjunctive normal form.
 * @return The minterms of the formula.
 * @throws std::invalid_argument If the formula is not in DNF.
 */
std::vector<Minterm> extract_minterms_from_dnf(const spot::formula &formula);
} // namespace reach_flow::model_checking::spot_helper
