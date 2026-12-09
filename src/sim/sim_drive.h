/* C-style access to the simulated drive, for tools and tests. */
#ifndef SIM_DRIVE_H
#define SIM_DRIVE_H

#ifdef __cplusplus
extern "C" {
#endif

void sim_drive_reset(void);

/* Ground-truth pose of the simulated robot (mm and degrees). */
void sim_drive_pose(double* x, double* y, double* a);

#ifdef __cplusplus
}
#endif

#endif /* SIM_DRIVE_H */
