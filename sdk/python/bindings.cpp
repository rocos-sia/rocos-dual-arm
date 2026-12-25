#include <rocos/robot.hpp>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
namespace py = pybind11;
using namespace rocos::robot;
PYBIND11_MODULE(_rocos_robot, m) {
    py::enum_<Phase>(m, "Phase")
        .value("IDLE", Phase::IDLE)
        .value("STARTING", Phase::STARTING)
        .value("READY", Phase::READY)
        .value("RUNNING", Phase::RUNNING)
        .value("DRAINING", Phase::DRAINING)
        .value("STOPPING", Phase::STOPPING)
        .value("STOPPED", Phase::STOPPED)
        .value("FAULT", Phase::FAULT);
    py::class_<Receipt>(m, "Receipt")
        .def_readonly("seq", &Receipt::seq)
        .def_readonly("skipped", &Receipt::skipped);
    py::class_<RobotAction>(m, "RobotAction")
        .def(py::init([](std::vector<double> q, unsigned mask, std::array<double, 14> dq, unsigned velocity) {
                 RobotAction a;
                 a.q(q);
                 a.mask(mask);
                 a.dq(dq);
                 a.velocity_mask(velocity);
                 return a;
             }),
             py::arg("q"), py::arg("mask") = 15, py::arg("dq") = std::array<double, 14>{},
             py::arg("velocity_mask") = 0)
        .def_property_readonly("q", [](const RobotAction &a) { return a.q(); })
        .def_property_readonly("dq", [](const RobotAction &a) { return a.dq(); })
        .def_property_readonly("mask", [](const RobotAction &a) { return a.mask(); })
        .def_property_readonly("velocity_mask", [](const RobotAction &a) { return a.velocity_mask(); });
    auto state = py::class_<RobotState>(m, "RobotState");
    state
        .def_property_readonly("instance",
                               [](const RobotState &s) { return std::string(s.instance().c_str()); })
        .def_property_readonly("reason", [](const RobotState &s) { return std::string(s.reason().c_str()); });
#define FIELD(name) state.def_property_readonly(#name, [](const RobotState &s) { return s.name(); })
    FIELD(phase);
    FIELD(generation);
    FIELD(mask);
    FIELD(valid_mask);
    FIELD(stopped_mask);
    FIELD(normal_mask);
    FIELD(accepted);
    FIELD(dispatched);
    FIELD(source_seq);
    FIELD(source_row);
    FIELD(pending);
    FIELD(skipped);
    FIELD(stamp_ns);
    FIELD(plan_end_ns);
    FIELD(source_ns);
    FIELD(applied);
    FIELD(hand_dof);
    FIELD(maximum);
    FIELD(channel_order);
    FIELD(velocity);
    FIELD(torque);
    FIELD(current);
    FIELD(force);
    FIELD(tactile);
    FIELD(tactile_count);
    FIELD(velocity_mask);
    FIELD(torque_mask);
    FIELD(current_mask);
    FIELD(force_mask);
    FIELD(tactile_mask);
    FIELD(auxiliary_ns);
    FIELD(freshness_ns);
    FIELD(auxiliary_timeout_ns);
    state
        .def_property_readonly("left_model",
                               [](const RobotState &s) { return std::string(s.left_model().c_str()); })
        .def_property_readonly("right_model",
                               [](const RobotState &s) { return std::string(s.right_model().c_str()); });
    FIELD(actual);
    FIELD(reference);
    FIELD(normal);
#undef FIELD
    py::class_<RobotClient>(m, "Client")
        .def(py::init<unsigned, const std::string &>())
        .def("get_observation", &RobotClient::get_observation)
        .def("acquire", &RobotClient::acquire, py::call_guard<py::gil_scoped_release>())
        .def("send_action", &RobotClient::send_action, py::call_guard<py::gil_scoped_release>())
        .def("send_action_chunk", &RobotClient::send_action_chunk, py::call_guard<py::gil_scoped_release>())
        .def("finish", &RobotClient::finish, py::call_guard<py::gil_scoped_release>())
        .def("abort", &RobotClient::abort, py::call_guard<py::gil_scoped_release>());
}
