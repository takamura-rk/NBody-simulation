#include <unity.h>
#include <stdlib.h>
#include "Nbody.h"
#include "integrator.h"
// test_NBody.c
extern void test_NBody_creat();
extern void test_NBody_distance();
extern void test_NBody_acceleration();
extern void test_NBody_kinetic_energy();
extern void test_2Body_potential_energy();
extern void test_3Body_potential_energy();
extern void test_NBody_momentum_x();
extern void test_NBody_momentum_y();

// test_integrator.c
extern void test_euler_explicite_step();
extern void test_euler_symplectic_step();
extern void test_euler_implicite_step();
extern void test_leapfrog_step();
extern void test_RK2_step();
extern void test_RK4_step();

void setUp(void) {}
void tearDown(void) {}

int main(void){
    
    UNITY_BEGIN();
    
    RUN_TEST(test_NBody_creat);
    RUN_TEST(test_NBody_distance);
    RUN_TEST(test_NBody_acceleration);
    RUN_TEST(test_NBody_kinetic_energy);
    RUN_TEST(test_2Body_potential_energy);
    RUN_TEST(test_3Body_potential_energy);
    RUN_TEST(test_NBody_momentum_x);
    RUN_TEST(test_NBody_momentum_y);

    RUN_TEST(test_euler_explicite_step);
    RUN_TEST(test_euler_symplectic_step);
    RUN_TEST(test_euler_implicite_step);
    RUN_TEST(test_leapfrog_step);
    RUN_TEST(test_RK2_step);
    RUN_TEST(test_RK4_step);

    return UNITY_END();
}