#ifndef GRAV_FF_TABLE_H
#define GRAV_FF_TABLE_H

/* 台阶轮重力/摩擦静态保持前馈（mA），由 grav_map.csv 生成 */
#define GRAV_FF_N  (271)

float GravFF_L(float angle_deg);
float GravFF_R(float angle_deg);

#endif /* GRAV_FF_TABLE_H */
