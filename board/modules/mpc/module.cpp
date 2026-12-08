#ifndef VERSION
#define VERSION 1
#endif

#include "api.h"
#include "mpc.h"

extern "C" char _image_end;

Model model;
float g[N];
Controller ctl;

void init() {
    model = make_model();
    make_pulse_response(model, g);
    model.step = compute_step(model, g);
    controller_init(ctl);
}

float step(const Inputs& in) {
    return control_step(ctl, model, g, in.x1, in.x2, in.target);
}

[[gnu::section(".header"), gnu::used]]
const ControllerHeader header = {MAGIC, VERSION, 0, &_image_end, 11000, init, step};
