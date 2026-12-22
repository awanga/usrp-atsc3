// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// frame_receiver_python.cc — pybind11 bindings for frame_receiver block

#include "atsc3_frame_receiver.h"
#include "docstrings.h"

#include <gnuradio/block.h>
#include <pybind11/pybind11.h>

namespace py = pybind11;

void bind_frame_receiver(py::module_& m) {
    using fr = gr::atsc3::frame_receiver;
    py::class_<fr, gr::block, gr::basic_block, std::shared_ptr<fr>>(m, "frame_receiver",
                                                                    DOC_FRAME_RECEIVER)
        .def(py::init(&fr::make), py::arg("sample_rate"), py::arg("plp_id"),
             py::arg("max_frame_seconds") = 1.0, DOC_FRAME_RECEIVER_MAKE)
        .def("frames", &fr::frames)
        .def("frames_ok", &fr::frames_ok)
        .def("fec_blocks", &fr::fec_blocks)
        .def("fec_blocks_ok", &fr::fec_blocks_ok);
}
