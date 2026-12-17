#include "glayout/vpsc.h"
#include "tinytest.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace glayout;

namespace {


VpscResult solve_checked(const VpscProblem& p) {
    VpscResult r;
    const auto status = solve_vpsc(p, r);
    if (!status) check(false, "%s", (std::string("VPSC solve failure: " + status.message)).c_str());
    VpscCertificate external;
    check(static_cast<bool>(verify_vpsc(p, r, external)), "external KKT verifier must pass");
    check_within(r.certificate.objective, external.objective, 1e-8);
    check(r.positions.size() == p.variables.size(), "one position per variable");
    check(r.multipliers.size() == p.constraints.size(), "one multiplier per constraint");
    return r;
}

std::map<std::string, double> by_id(const VpscProblem& p, const VpscResult& r) {
    std::map<std::string, double> result;
    for (std::size_t i = 0; i < p.variables.size(); ++i) result[p.variables[i].id] = r.positions[i];
    return result;
}

void check_witness(const VpscProblem& p, const VpscStatus& status) {
    check(status.error == VpscError::Infeasible, "must be infeasible");
    check(!status.infeasible_cycle.empty(), "infeasibility cycle must be present");
    double gap_sum = 0.0;
    for (std::size_t i = 0; i < status.infeasible_cycle.size(); ++i) {
        const auto& w = status.infeasible_cycle[i];
        check(w.constraint_index < p.constraints.size(), "witness index in range");
        const auto& c = p.constraints[w.constraint_index];
        check(!w.reversed || c.equality, "only equality can reverse arc");
        gap_sum += w.reversed ? -c.gap : c.gap;
        const auto& next = status.infeasible_cycle[(i + 1) % status.infeasible_cycle.size()];
        const auto& next_constraint = p.constraints[next.constraint_index];
        const auto end = w.reversed ? c.left : c.right;
        const auto beginning = next.reversed ? next_constraint.right : next_constraint.left;
        check(end == beginning, "witness arcs form a directed cycle");
    }
    check(gap_sum > 0, "infeasibility witness has strictly positive total gap");
}
}

suite("glayout vpsc") {
    it("solves the variable placement problem") {

        {
            VpscProblem p;
            VpscResult r = solve_checked(p);
            check(r.positions.empty() && r.multipliers.empty(), "empty model works");
        }
        {
            VpscProblem p{{{"left", 0.0, 1.0}, {"right", 0.0, 1.0}}, {{0, 1, 10.0}}};
            const auto r = solve_checked(p);
            check_within(r.positions[0], -5.0, 1e-7);
            check_within(r.positions[1], 5.0, 1e-7);
            check_within(r.multipliers[0], 5.0, 1e-7);
            check_within(r.certificate.objective, 25.0, 1e-6);
            check_within(r.certificate.dual_lower_bound, 25.0, 1e-6);
            check(r.sweeps > 0, "constrained solve uses coordinate steps");
        }
        {
            // Weighted analytic minimizer: w_left=1, w_right=3, gap=8.
            VpscProblem p{{{"a", 0.0, 1.0}, {"b", 0.0, 3.0}}, {{0, 1, 8.0}}};
            const auto r = solve_checked(p);
            check_within(r.positions[0], -6.0, 1e-7);
            check_within(r.positions[1], 2.0, 1e-7);
            check_within(r.multipliers[0], 6.0, 1e-7);
        }
        {
            VpscProblem p{{{"a", 0.0, 1.0}, {"b", 0.0, 1.0}, {"c", 0.0, 1.0}},
                          {{0, 1, 5.0}, {1, 2, 5.0}}};
            const auto r = solve_checked(p);
            check_within(r.positions[0], -5.0, 1e-5);
            check_within(r.positions[1], 0.0, 1e-5);
            check_within(r.positions[2], 5.0, 1e-5);
        }
        {
            VpscProblem p{{{"a", 3.0, 1.0}, {"b", 8.0, 1.0}}, {{0, 1, 5.0}}};
            const auto r = solve_checked(p);
            check_within(r.positions[0], 3.0, 0.0);
            check_within(r.positions[1], 8.0, 0.0);
            check_within(r.multipliers[0], 0.0, 0.0);
            check(r.sweeps == 0, "initial desires satisfy KKT");
        }
        {
            VpscProblem p{{{"a", 0, 1}, {"b", 0, 1}}, {{0, 1, 12.0, true}}};
            const auto r = solve_checked(p);
            check_within(r.positions[0], -6.0, 1e-7);
            check_within(r.positions[1], 6.0, 1e-7);
        }
        {
            VpscProblem p{{{"a", -100, 1}, {"b", 100, 1}}, {{0, 1, -10.0, true}}};
            const auto r = solve_checked(p);
            check_within(r.positions[1] - r.positions[0], -10.0, 1e-7);
            check(r.multipliers[0] < 0.0, "equality dual is unrestricted");
        }
        {
            // Feasible cycle with non-positive total gap.
            VpscProblem p{{{"a", 0, 1}, {"b", 0, 1}}, {{0, 1, 4.0}, {1, 0, -5.0}}};
            const auto r = solve_checked(p);
            check(r.positions[1] - r.positions[0] >= 4.0 - 1e-6, "feasible cycle left-right");
            check(r.positions[1] - r.positions[0] <= 5.0 + 1e-6, "feasible cycle right-left");
        }
        {
            VpscProblem p{{{"a", 0, 1}, {"b", 0, 1}}, {{0, 1, 4.0}, {1, 0, 2.0}}};
            VpscResult r;
            const auto s = solve_vpsc(p, r);
            check_witness(p, s);
            check(r.positions.empty() && r.multipliers.empty(), "no partial success for infeasible case");
        }
        {
            VpscProblem p{{{"a", 0, 1}, {"b", 0, 1}}, {{0, 1, 3.0, true}, {1, 0, 1.0}}};
            VpscResult r;
            check_witness(p, solve_vpsc(p, r));
        }
        {
            VpscProblem p{{{"a", 0, 1}}, {{0, 0, 1.0}}};
            VpscResult r;
            check_witness(p, solve_vpsc(p, r));
            p.constraints[0].gap = 0.0;
            check(static_cast<bool>(solve_vpsc(p, r)), "self inequality with zero gap is feasible");
            p.constraints[0].gap = 1.0;
            p.constraints[0].equality = true;
            check_witness(p, solve_vpsc(p, r));
        }
        {
            // Independent oracle for repeated identity-preserving reordering.
            VpscProblem original{{{"a", 0, 1}, {"b", 0, 1}, {"c", 0, 1}},
                                 {{0, 1, 4}, {1, 2, 5}, {0, 2, 10}}};
            VpscProblem reordered{{original.variables[2], original.variables[0], original.variables[1]},
                                  {{1, 2, 4}, {1, 0, 10}, {2, 0, 5}}};
            const auto a = solve_checked(original);
            const auto b = solve_checked(reordered);
            const auto pa = by_id(original, a);
            const auto pb = by_id(reordered, b);
            check(pa.size() == pb.size(), "permutation cardinality");
            for (const auto& v : pa) check_within(v.second, pb.at(v.first), 1e-8);
        }
        {
            VpscProblem p{{{"a", 0, 1}, {"b", 0, 1}}, {{0, 1, 10}}};
            auto r = solve_checked(p);
            r.positions[0] += 0.5;
            VpscCertificate audit;
            check(verify_vpsc(p, r, audit).error == VpscError::CertificateFailed,
                    "tampered primal vector rejected");
            r = solve_checked(p);
            r.multipliers[0] = -1.0;
            check(verify_vpsc(p, r, audit).error == VpscError::CertificateFailed,
                    "tampered dual vector rejected");
            r = solve_checked(p);
            r.multipliers[0] = -1e-12;
            check(verify_vpsc(p, r, audit).error == VpscError::CertificateFailed,
                    "even a tiny negative inequality multiplier invalidates the dual lower bound");
            r = solve_checked(p);
            r.certificate.objective = -1234; // must not be trusted by verifier
            check(static_cast<bool>(verify_vpsc(p, r, audit)), "certificate recomputed independently");
        }
        {
            VpscProblem p{{{"a", 0, 1}, {"b", 0, 1}, {"c", 0, 1}},
                          {{0, 1, 10}, {1, 2, 10}}};
            VpscOptions options; options.max_coordinate_updates = 1;
            VpscResult out;
            const auto s = solve_vpsc(p, out, options);
            check(s.error == VpscError::IterationLimit, "iteration limit typed error");
            check(out.positions.empty() && out.multipliers.empty(), "iteration failure atomic");
            options.max_coordinate_updates = 30;
            options.max_feasibility_checks = 1;
            check(solve_vpsc(p, out, options).error == VpscError::CapacityExceeded,
                    "feasibility budget typed error");
        }
        {
            VpscProblem p{{{"a", 0, 1}, {"a", 0, 1}}, {}};
            VpscResult out;
            check(solve_vpsc(p, out).error == VpscError::DuplicateVariableId, "duplicate ids rejected");
            p.variables[1].id = "b";
            p.variables[1].weight = 0;
            check(solve_vpsc(p, out).error == VpscError::InvalidVariable, "zero weights rejected");
            p.variables[1].weight = 1;
            p.constraints.push_back({0, 2, 1.0});
            check(solve_vpsc(p, out).error == VpscError::InvalidConstraint, "dangling constraints rejected");
            p.constraints.clear();
            VpscOptions opt; opt.max_variables = 1;
            check(solve_vpsc(p, out, opt).error == VpscError::CapacityExceeded, "variable capacity bound");
            opt.max_variables = 10; opt.tolerance = -1.0;
            check(solve_vpsc(p, out, opt).error == VpscError::InvalidOptions, "invalid tolerance rejected");
            check(out.positions.empty(), "error clears prior output");
        }
        {
            // A mathematically sub-resolution equality cycle must not be
            // presented as a definitively validated infeasibility witness.
            VpscProblem p{{{"a", 0, 1}, {"b", 0, 1}, {"c", 0, 1}},
                          {{0, 1, 0.1, true}, {1, 2, 0.2, true},
                           {2, 0, -0.30000000000000004, true}}};
            VpscResult r;
            const auto status = solve_vpsc(p, r);
            // long double is 64-bit on MSVC/AppleClang, extended on
            // typical Linux x86. Sub-resolution inconsistency may disappear
            // under arithmetic rounding, then the numeric KKT audit can pass.
            // Neither outcome may claim a definitive infeasibility witness.
            check(status.error == VpscError::None ||
                    status.error == VpscError::InvalidNumerics,
                    "sub-resolution cycle is certified numerically or indeterminate");
            check(status.infeasible_cycle.empty(), "no spurious infeasibility witness");
            if (status) {
                VpscCertificate audit;
                check(static_cast<bool>(verify_vpsc(p, r, audit)),
                        "a numerically accepted near-zero cycle has a checked KKT certificate");
            } else {
                check(r.positions.empty(), "indeterminate result returns no partial positions");
            }
        }
        {
            // Deterministic property exercise: all constraints are generated
            // from a feasible integral witness, including equality constraints.
            std::uint32_t state = 0x13579bdfu;
            const auto next = [&state]() -> std::uint32_t {
                state = 1664525u * state + 1013904223u;
                return state;
            };
            for (int repeat = 0; repeat < 45; ++repeat) {
                VpscProblem p;
                const std::size_t n = 2 + next() % 7;
                std::vector<double> witness(n);
                for (std::size_t i = 0; i < n; ++i) {
                    witness[i] = static_cast<int>(next() % 41) - 20;
                    p.variables.push_back({"property_" + std::to_string(i),
                                          static_cast<double>(static_cast<int>(next() % 61) - 30),
                                          static_cast<double>(1 + next() % 5)});
                }
                for (std::size_t j = 0; j < 2 * n; ++j) {
                    std::size_t left = next() % n;
                    std::size_t right = next() % n;
                    if (left == right) right = (right + 1) % n;
                    const bool equality = next() % 7 == 0;
                    const double gap = witness[right] - witness[left] -
                                       (equality ? 0.0 : static_cast<double>(1 + next() % 10));
                    p.constraints.push_back({left, right, gap, equality});
                }
                const auto r = solve_checked(p);
                for (const auto& v : r.positions)
                    check(std::isfinite(v), "random feasible witness result finite");
            }
        }
        {
            // Hard pin is an exact coordinate, not an enormous soft weight.
            VpscProblem p{{{"anchor", 0, 1, true}, {"free", 0, 1}}, {{0, 1, 10}}};
            const auto r = solve_checked(p);
            check_within(r.positions[0], 0.0, 0.0);
            check_within(r.positions[1], 10.0, 1e-7);
            check_within(r.multipliers[0], 10.0, 1e-7);
            check_within(r.certificate.objective, 50.0, 1e-6);
            auto corrupted = r;
            corrupted.positions[0] += 1e-12;
            VpscCertificate audit;
            check(verify_vpsc(p, corrupted, audit).error == VpscError::CertificateFailed,
                    "pinned coordinate never moves, even within a tolerance");
        }
        {
            // An unconstrained free variable is not translated when another
            // component contains a pinned constraint.
            VpscProblem p{{{"anchor", 0, 1, true}, {"free", 0, 1},
                           {"isolated", -70, 1}}, {{0, 1, 10}}};
            const auto r = solve_checked(p);
            check_within(r.positions[1], 10.0, 1e-7);
            check_within(r.positions[2], -70.0, 0);
        }
        {
            VpscProblem p{{{"anchor", 2, 1, true}, {"free", 0, 1},
                           {"other", 12, 1, true}},
                          {{0, 1, 5}, {1, 2, 5}}};
            const auto r = solve_checked(p);
            check_within(r.positions[0], 2, 0);
            check_within(r.positions[1], 7, 1e-7);
            check_within(r.positions[2], 12, 0);
        }
        {
            VpscProblem p{{{"anchor", 0, 1, true}, {"other", 5, 1, true}},
                          {{0, 1, 10}}};
            VpscResult result;
            const auto status = solve_vpsc(p, result);
            check(status.error == VpscError::Infeasible, "conflicting pins give Infeasible");
            check(result.positions.empty(), "infeasible pinned output transactional");
            bool found_pin_arc = false;
            for (const auto& arc : status.infeasible_cycle) {
                if (arc.fixed_variable) {
                    check(arc.constraint_index < p.variables.size(), "pin witness names original variable");
                    found_pin_arc = true;
                } else {
                    check(arc.constraint_index < p.constraints.size(), "separation witness names constraint");
                }
            }
            check(found_pin_arc, "infeasible pin cycle contains hard-coordinate witness");
        }
    }
}
