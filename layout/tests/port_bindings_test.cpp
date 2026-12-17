#include "glayout/port_bindings.h"
#include "tinytest.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

using namespace glayout;

namespace {
void close(double a, double b, const char* why) {
    if (std::abs(a - b) > 1e-8) check(false, "%s", (std::string(why)).c_str());
}
} // namespace

suite("glayout port bindings") {
    it("binds measured named ports to node sides") {

        Layout l;
        l.nodes = {{20.0, 30.0, 80.0, 40.0}, {200.0, 90.0, 30.0, 60.0}};
        std::vector<MeasuredNamedPort> input{
            {1, "entry", Side::West, {0.0, 45.0}},
            {0, "south", Side::South, {16.0, 40.0}},
            {0, "exit", Side::East, {80.0, 10.0}},
            {0, "corner", Side::North, {80.0, 0.0}}
        };
        NamedPortBindings bound;
        check(static_cast<bool>(bind_named_ports(l, input, bound)), "bind precise measured ports");
        check(bound.ports.size() == 4, "port count");
        const auto* exit = find_named_port(bound, 0, "exit");
        const auto* entry = find_named_port(bound, 1, "entry");
        const auto* corner = find_named_port(bound, 0, "corner");
        check(exit && entry && corner, "all measured names found");
        check(exit->port.side == Side::East, "correct measured side");
        check_within(exit->port.offset, 0.25, 1e-8);
        check_within(exit->world_anchor.x, 100.0, 1e-8);
        check_within(exit->world_anchor.y, 40.0, 1e-8);
        check_within(entry->port.offset, 0.75, 1e-8);
        check_within(entry->world_anchor.x, 200.0, 1e-8);
        check_within(entry->world_anchor.y, 135.0, 1e-8);
        check_within(corner->port.offset, 1.0, 1e-8);
        check(!find_named_port(bound, 0, "missing"), "missing name is not guessed");
        check(!find_named_port(bound, 1, "exit"), "names are node scoped");
        auto other = input;
        std::reverse(other.begin(), other.end());
        NamedPortBindings reordered;
        check(static_cast<bool>(bind_named_ports(l, other, reordered)), "reordered measurements work");
        for (std::size_t i = 0; i < bound.ports.size(); ++i) {
            check(bound.ports[i].node == reordered.ports[i].node &&
                    bound.ports[i].name == reordered.ports[i].name,
                    "canonical ordering independent of input order");
        }

        Layout large;
        constexpr double along = 0x1p30;
        constexpr double width = 49.0 * along;
        large.nodes = {{0.0, 9e10, width, 40.0}};
        std::vector<MeasuredNamedPort> large_input{{0, "north", Side::North, {along, 0.0}}};
        check(static_cast<bool>(bind_named_ports(large, large_input, bound)),
                "exact local measurement survives world anchor rounding");
        const auto* north = find_named_port(bound, 0, "north");
        check(north && north->port.side == Side::North && north->port.offset == along / width,
                "large port preserves its explicit side and offset");
        check(north->world_anchor.x == width * north->port.offset &&
                north->world_anchor.y == large.nodes[0].y,
                "large port uses the router's anchor formula");
        large_input.front().local_anchor.y = 2.0 * NamedPortOptions{}.boundary_tolerance;
        check(bind_named_ports(large, large_input, bound).error == NamedPortError::InvalidMeasurement,
                "large world coordinates preserve strict local boundary tolerance");
        check(bound.ports.empty(), "failed large-coordinate binding clears output");

        constexpr double extent = 0x1p34;
        large.nodes.front().width = extent;
        const double beyond = std::nextafter(extent, std::numeric_limits<double>::infinity());
        NamedPortOptions rounded_limit;
        rounded_limit.boundary_tolerance = (beyond - extent) * 0.75;
        large_input.front().local_anchor = {beyond, 0.0};
        check(bind_named_ports(large, large_input, bound, rounded_limit).error == NamedPortError::InvalidMeasurement,
                "rounded endpoint addition cannot widen local tolerance");

        auto bad = input;
        bad.push_back(input.front());
        check(bind_named_ports(l, bad, bound).error == NamedPortError::DuplicateName,
                "same name on a node is rejected");
        check(bound.ports.empty(), "failure clears all binding output");
        bad = input;
        bad[0].local_anchor.x = 4.0;
        check(bind_named_ports(l, bad, bound).error == NamedPortError::InvalidMeasurement,
                "interior attachment point is not moved to border");
        bad = input;
        bad[0].local_anchor.y = 90.0;
        check(bind_named_ports(l, bad, bound).error == NamedPortError::InvalidMeasurement,
                "out of bounds local measurement rejected");
        bad = input;
        bad[0].side = Side::Auto;
        check(bind_named_ports(l, bad, bound).error == NamedPortError::InvalidMeasurement,
                "Auto cannot substitute for a measured direction");
        bad = input;
        bad[0].local_anchor.y = std::numeric_limits<double>::infinity();
        check(bind_named_ports(l, bad, bound).error == NamedPortError::InvalidMeasurement,
                "nonfinite measurement rejected");
        bad = input;
        bad[0].name.clear();
        check(bind_named_ports(l, bad, bound).error == NamedPortError::InvalidMeasurement,
                "empty name rejected");
        bad = input;
        bad[0].node = 2;
        check(bind_named_ports(l, bad, bound).error == NamedPortError::InvalidMeasurement,
                "invalid node index rejected");
        bad = input;
        NamedPortOptions limited;
        limited.max_ports = 1;
        check(bind_named_ports(l, bad, bound, limited).error == NamedPortError::CapacityExceeded,
                "bounded port count");
        limited = {};
        limited.boundary_tolerance = 1.0;
        check(bind_named_ports(l, bad, bound, limited).error == NamedPortError::InvalidOptions,
                "excessively loose coordinate tolerance forbidden");
        l.nodes[0].width = std::numeric_limits<double>::quiet_NaN();
        check(bind_named_ports(l, input, bound).error == NamedPortError::InvalidLayout,
                "bad graph rectangles rejected");
    }
}
