#include <stdio.h>
#include <stdlib.h>
#include "Nbody.h"
#include "simulation.h"
#include "integrator.h"

#define N 3

// Remet le système dans son état initial (copie des valeurs, pas des pointeurs)
static void init_system(NBody* system){
    const double x[N]    = {0.0, 1.0, 2.0};
    const double y[N]    = {0.0, 1.0, 2.0};
    const double vx[N]   = {1.0, 2.0, 0.0};
    const double vy[N]   = {0.0, 1.0, 1.0};
    const double mass[N] = {1.0, 2.0, 3.0};

    for(int i=0; i<N; i++){
        system->x[i]    = x[i];
        system->y[i]    = y[i];
        system->vx[i]   = vx[i];
        system->vy[i]   = vy[i];
        system->mass[i] = mass[i];
    }
    compute_acceleration(system);   // accélérations cohérentes avec les positions
}

static void print_system(const char* name, const NBody* system){
    printf("=== %s ===\n", name);
    for(int i=0; i<system->N_part; i++){
        printf("particule %d : x=%.12f y=%.12f vx=%.12f vy=%.12f\n",
               i, system->x[i], system->y[i], system->vx[i], system->vy[i]);
    }
}

int main(void){
    const char* names[]  = {"Euler explicite", "Euler implicite", "RK2", "RK4"};
    Integrator solvers[] = {euler_explicite_step, euler_implicite_step, RK2_step, RK4_step};

    NBody* system = nbody_creat(N);

    for(int s=0; s<4; s++){
        init_system(system);
        simulate(system, solvers[s], 0.0, 20.0, 100);
        print_system(names[s], system);
    }

    nbody_destroy(system);
    return 0;
}