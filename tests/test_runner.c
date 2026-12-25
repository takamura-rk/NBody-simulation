#include <unity.h>
#include <stdlib.h>
#include "Nbody.h"

extern void test_NBody_creat();
extern void test_NBody_distance();
extern void test_NBody_acceleration();
extern void test_NBody_kinetic_energy();
extern void test_2Body_potential_energy();
extern void test_3Body_potential_energy();
extern void test_NBody_momentum_x();
extern void test_NBody_momentum_y();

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

    return UNITY_END();
}