#include "cr_reach_flow/layers/semantic/splitters/minterm_base_set_splitter.hpp"

#include "cr_reach_flow/model_checking/predicates/predicate.hpp"

#include <ranges>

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
                 params.predicate_config.route_lanelet_ids),
      predicate_factory(params.predicate_config) {}

std::vector<std::pair<Minterm, std::vector<BaseSet>>>
MintermBaseSetSplitter::split_to_minterms(int step, BaseSet &base_set, const std::vector<Minterm> &minterms) {
    std::vector<std::pair<Minterm, std::vector<BaseSet>>> result{};
    LiteralSet finished_literals{};

    // Does any of the predicates require lanelet information?
    // TODO: Reuse the predicates?
    auto requires_lanelets = false;
    for (const auto &minterm : minterms) {
        requires_lanelets =
            std::ranges::any_of(minterm | std::views::transform([this](const auto &literal) {
                                    return predicate_factory.predicate_from_proposition(literal.first, literal.second);
                                }),
                                [](const auto &pred) { return pred->lanelets_required(); });
        if (requires_lanelets) {
            break;
        }
    }

    auto base_sets = std::vector<RegionBaseSet>{RegionBaseSet{.base_set = std::move(base_set), .region = std::nullopt}};

    if (requires_lanelets) {
        // We always regionize the base set immediately if any predicate needs lanelet information
        // By doing so, we can detect untouched base sets better later on in SemanticSplitterBase::deduplicate_base_sets
        auto regionized = regionizer.regionize(base_sets[0].base_set);
        std::vector<RegionBaseSet> regionized_base_sets;
        regionized_base_sets.reserve(regionized.size());
        std::ranges::move(regionized | std::views::transform([](auto &pair) {
                              return RegionBaseSet{.base_set = std::move(pair.first), .region = std::move(pair.second)};
                          }),
                          std::back_inserter(regionized_base_sets));
        base_sets = std::move(regionized_base_sets);
    }

    split_to_minterms_rec(step, std::move(base_sets), minterms, finished_literals, result);
    return result;
}

void MintermBaseSetSplitter::split_to_minterms_rec(int step, std::vector<RegionBaseSet> base_sets,
                                                   const std::vector<Minterm> &minterms,
                                                   const LiteralSet &finished_literals,
                                                   std::vector<std::pair<Minterm, std::vector<BaseSet>>> &result) {
    // BASE CASE: if there are no reachable sets or no minterms, we are done
    if (base_sets.empty() || minterms.empty()) {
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
        std::vector<BaseSet> plain_base_sets;
        plain_base_sets.reserve(base_sets.size());
        std::ranges::move(base_sets | std::views::transform([](auto &base_set) { return base_set.base_set; }),
                          std::back_inserter(plain_base_sets));
        result.emplace_back(finished_literals, plain_base_sets);
        return;
    }
    const auto &literal_to_split = literal_to_split_opt.value();

    // partition the minterms into those that contain the literal and those that don't
    auto [not_has_literal, has_literal] = partition_minterms(literal_to_split, minterms);

    // if there are minterms that don't contain the current literal, we have to clone the reach nodes before restricting
    // so that we can keep the original nodes for those minterms
    auto restricted_reachable_sets = restrict_to_literal(step, base_sets, literal_to_split, !not_has_literal.empty());

    // recurse to split along the remaining literals
    split_to_minterms_rec(step, std::move(base_sets), not_has_literal, finished_literals, result);

    // we need to copy the set here to not interfere with subsequent calls
    auto finished_literals_restricted = finished_literals;
    finished_literals_restricted.insert(literal_to_split);
    split_to_minterms_rec(step, std::move(restricted_reachable_sets), has_literal, finished_literals_restricted,
                          result);
}

std::vector<MintermBaseSetSplitter::RegionBaseSet>
MintermBaseSetSplitter::restrict_to_literal(int step, std::vector<RegionBaseSet> &base_sets, const Literal &literal,
                                            bool clone) {
    if (base_sets.empty()) {
        return {};
    }

    auto pred = predicate_factory.predicate_from_proposition(literal.first, literal.second);

    // We have regionized base sets, or the predicate does not need lanelet information
    std::vector<RegionBaseSet> restricted_base_sets{};
    for (auto &base_set : base_sets) {
        // restrict the reachable sets to the predicate
        auto &plain_base_set = base_set.base_set;
        auto restricted_sets = pred->restrict_base_set(step, clone ? plain_base_set : std::move(plain_base_set), world,
                                                       ego_ccs, base_set.region);
        std::ranges::move(restricted_sets | std::views::filter([](const auto &restricted_set) {
                              return !restricted_set.empty();
                          }) | std::views::transform([&base_set](auto &restricted_set) {
                              return RegionBaseSet{.base_set = std::move(restricted_set), .region = base_set.region};
                          }),
                          std::back_inserter(restricted_base_sets));
    }

    return restricted_base_sets;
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
