#ifndef SIMULATION_H
#define SIMULATION_H

#include<stdlib.h>
#include<stdio.h>
#include "Nbody.h"
#include "integrator.h"

typedef void (*Integrator)(NBody*, double);

void simulate(NBody* system, Integrator solver, double t0, double tn, int step);




#endif