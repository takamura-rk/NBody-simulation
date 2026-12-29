#include <unity.h>
#include <stdio.h>
#include <stdlib.h>
#include "Nbody.h"
#include "integrator.h"


#define DT  0.1
#define EPS 1e-12

/*Particule 0 (masse nulle) en (1,0), vitesse (0,1).
 * Particule 1 (G*m = 1) immobile à l'origine.
 */

NBody* make_system(void){
    NBody* s = nbody_creat(2);
    s->x[0] = 1.0;  s->y[0] = 0.0;  s->vx[0] = 0.0;  s->vy[0] = 1.0;
    s->x[1] = 0.0;  s->y[1] = 0.0;  s->vx[1] = 0.0;  s->vy[1] = 0.0;
    s->mass[0] = 0.0;
    s->mass[1] = 1.0 / (G);
    compute_acceleration(s);
    return s;
}

void acc(double x, double y, double* ax, double* ay){
    double r = hypot(x, y);
    *ax = -x/(r*r*r);
    *ay = -y/(r*r*r);
}

void check(const NBody* s, double x, double y, double vx, double vy){
    TEST_ASSERT_DOUBLE_WITHIN(EPS, x,  s->x[0]);
    TEST_ASSERT_DOUBLE_WITHIN(EPS, y,  s->y[0]);
    TEST_ASSERT_DOUBLE_WITHIN(EPS, vx, s->vx[0]);
    TEST_ASSERT_DOUBLE_WITHIN(EPS, vy, s->vy[0]);
}

void test_euler_explicite_step(){
    NBody* s = make_system();
    euler_explicite_step(s, DT);
    check(s, 1.0, 0.1, -0.1, 1.0);
    nbody_destroy(s);
}

void test_euler_symplectic_step(){
    NBody* s = make_system();
    euler_symplectic_step(s, DT);
    check(s, 0.99, 0.1, -0.1, 1.0);
    nbody_destroy(s);
}

void test_euler_implicite_step(){
    NBody* s = make_system();
    euler_implicite_step(s, DT);
    double ax, ay;
    acc(s->x[0], s->y[0], &ax, &ay);
    TEST_ASSERT_DOUBLE_WITHIN(1e-8, 1.0 + DT*s->vx[0], s->x[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-8, 0.0 + DT*s->vy[0], s->y[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-8, 0.0 + DT*ax, s->vx[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-8, 1.0 + DT*ay, s->vy[0]);
    nbody_destroy(s);
}


void test_leapfrog_step(){
    NBody* s = make_system();
    leapfrog_step(s, DT);
    double ax, ay;
    acc(0.995, 0.1, &ax, &ay);
    check(s, 0.995, 0.1, -0.05 + 0.5*DT*ax, 1.0 + 0.5*DT*ay);
    nbody_destroy(s);
}

void test_RK2_step(){
    NBody* s = make_system();
    RK2_step(s, DT);
    double ax, ay;
    acc(1.0, 0.05, &ax, &ay);          /* point milieu */
    check(s, 0.995, 0.1, DT*ax, 1.0 + DT*ay);
    nbody_destroy(s);
}

void test_RK4_step(){
    NBody* s = make_system();
    RK4_step(s, DT);

    double h = DT/2;
    double a1x = -1.0, a1y = 0.0, a2x, a2y, a3x, a3y, a4x, a4y;
    double k1x = 0.0,           k1y = 1.0;
    acc(1.0 + h*k1x,  h*k1y,  &a2x, &a2y);
    double k2x = h*a1x,         k2y = 1.0 + h*a1y;
    acc(1.0 + h*k2x,  h*k2y,  &a3x, &a3y);
    double k3x = h*a2x,         k3y = 1.0 + h*a2y;
    acc(1.0 + DT*k3x, DT*k3y, &a4x, &a4y);
    double k4x = DT*a3x,        k4y = 1.0 + DT*a3y;

    check(s,
          1.0 + DT/6*(k1x + 2*k2x + 2*k3x + k4x),
                DT/6*(k1y + 2*k2y + 2*k3y + k4y),
                DT/6*(a1x + 2*a2x + 2*a3x + a4x),
          1.0 + DT/6*(a1y + 2*a2y + 2*a3y + a4y));
    nbody_destroy(s);
}

