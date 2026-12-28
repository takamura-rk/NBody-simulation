#ifndef INTEGRATOR_H
#define INTEGRATOR_H

#include <stdio.h>
#include <stdlib.h>
#include "Nbody.h"

#define TOL 10e-10
#define Iter_max 100


void euler_explicite_step(NBody* system, double dt);

void euler_symplectic_step(NBody* system, double dt);

void euler_implicite_step(NBody* system, double dt);

void leapfrog_step(NBody* system, double dt);

void RK2_step(NBody* system, double dt);

void RK4_step(NBody* system, double dt);


#endif