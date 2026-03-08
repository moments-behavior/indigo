#ifndef TRIAL_GENERATOR
#define TRIAL_GENERATOR
#include "robot_base.h"
void generate_container_task(Curriculum *curr);
void generate_test_zoffset(Curriculum *curr);
void generate_train_fetch(Curriculum *curr);
void generate_old_config(Curriculum *curr);
void generate_test_more_objects(Curriculum *curr);
#endif
