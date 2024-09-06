#include "cr_reach_flow/layers/semantic/splitters/minterm_base_set_splitter.hpp"

#include "cr_reach_flow/model_checking/predicates/predicate.hpp"

using namespace reach_flow::layers::semantic::splitters;

using reach_flow::model_checking::Literal;
using reach_flow::model_checking::LiteralMap;
using reach_flow::model_checking::LiteralSet;
using reach_flow::model_checking::Minterm;
using reach_flow::model_checking::predicates::PredicateConfiguration;
using reach_flow::model_checking::predicates::PredicateFactory;
using reach_flow::sets::BaseSet;

MintermBaseSetSplitter::MintermBaseSetSplitter(std::shared_ptr<World> world,
                                               std::shared_ptr<geometry::CurvilinearCoordinateSystem> ego_ccs,
                                               const SemanticSplitterParameters &params)
    : world(std::move(world)), ego_ccs(std::move(ego_ccs)),
      regionizer(this->world, this->ego_ccs, params.lanelet_inflation_radius, params.minimum_region_area,
                 params.route_lanelet_ids),
      predicate_factory(PredicateConfiguration{}) {}

std::vector<std::pair<Minterm, std::vector<BaseSet>>>
MintermBaseSetSplitter::split_to_minterms(int step, const BaseSet &reachable_set,
                                          const std::vector<Minterm> &minterms) {
    std::vector<std::pair<Minterm, std::vector<BaseSet>>> result{};
    LiteralSet finished_literals{};
    std::vector<BaseSet> reachable_sets{reachable_set};
    split_to_minterms_rec(step, reachable_sets, minterms, finished_literals, result);
    return result;
}

void MintermBaseSetSplitter::split_to_minterms_rec(int step, std::vector<BaseSet> &reachable_sets,
                                                   const std::vector<Minterm> &minterms,
                                                   const LiteralSet &finished_literals,
                                                   std::vector<std::pair<Minterm, std::vector<BaseSet>>> &result) {
    // BASE CASE: if there are no reachable sets or no minterms, we are done
    if (reachable_sets.empty() || minterms.empty()) {
        return;
    }

    // select the next literal to split on
    auto literal_to_split_opt = choose_next_literal(minterms, finished_literals);

    // BASE CASE: if there is no literal to split, we are done
    if (!literal_to_split_opt.has_value()) {
        // if we did not find a literal to split, all remaining minterms are the same.
        assert(minterms.size() == 1);
        // moreover, the literals in the remaining minterms are all finished.
        assert(minterms[0] == finished_literals);
        // write the reachable sets to the result
        result.emplace_back(finished_literals, reachable_sets);
        return;
    }
    auto literal_to_split = literal_to_split_opt.value();

    // partition the minterms into those that contain the literal and those that don't
    auto [not_has_literal, has_literal] = partition_minterms(literal_to_split, minterms);

    // if there are minterms that don't contain the current literal, we have to clone the reach nodes before restricting
    // so that we can keep the original nodes for those minterms
    auto restricted_reachable_sets =
        restrict_to_literal(step, reachable_sets, literal_to_split, !not_has_literal.empty());

    // recurse to split along the remaining literals
    split_to_minterms_rec(step, reachable_sets, not_has_literal, finished_literals, result);

    // we need to copy the set here to not interfere with subsequent calls
    auto finished_literals_restricted = finished_literals;
    finished_literals_restricted.insert(literal_to_split);
    split_to_minterms_rec(step, restricted_reachable_sets, has_literal, finished_literals_restricted, result);
}

std::vector<BaseSet> MintermBaseSetSplitter::restrict_to_literal(int step, std::vector<BaseSet> &reachable_sets,
                                                                 const Literal &literal, bool clone) {
    auto pred = predicate_factory.predicate_from_proposition(literal.first, literal.second);

    std::vector<BaseSet> restricted_reachable_sets{};
    for (auto &node : reachable_sets) {
        // restrict the reachable sets to the predicate
        auto restricted_sets = pred->restrict_base_set(step, clone ? node : std::move(node), world, ego_ccs, {});
        std::erase_if(restricted_sets, [](const auto &reachable_set) { return reachable_set.empty(); });
        std::ranges::move(restricted_sets, std::back_inserter(restricted_reachable_sets));
    }

    return restricted_reachable_sets;
}

std::pair<std::vector<Minterm>, std::vector<Minterm>>
MintermBaseSetSplitter::partition_minterms(const Literal &literal, const std::vector<Minterm> &minterms) {
    std::vector<Minterm> not_needs_literal{};
    std::vector<Minterm> needs_literal{};

    std::ranges::partition_copy(minterms, std::back_inserter(needs_literal), std::back_inserter(not_needs_literal),
                                [&](const auto &minterm) { return std::ranges::count(minterm, literal) > 0; });

    return {not_needs_literal, needs_literal};
}

std::optional<Literal> MintermBaseSetSplitter::choose_next_literal(const std::vector<Minterm> &minterms,
                                                                   const LiteralSet &ignored_literals) {
    LiteralMap<int> literal_counts;
    for (const auto &minterm : minterms) {
        for (const auto &literal : minterm) {
            ++literal_counts[literal];
        }
    }

    // remove ignored literals
    // Removing ignored literals after counting is more efficient than not counting them in the first place,
    // as for this we would need to do a set lookup in each iteration of the inner loop above
    for (const auto &ignored_literal : ignored_literals) {
        literal_counts.erase(ignored_literal);
    }

    // TODO: we could choose a different ordering here or make this configurable
    auto best_candidate =
        std::max_element(literal_counts.begin(), literal_counts.end(), [](const auto &count1, const auto &count2) {
            // the literals that occur most often are the best candidates for the next literal
            return count1.second < count2.second;
        });

    return best_candidate == literal_counts.end() ? std::nullopt : std::optional<Literal>{best_candidate->first};
}
