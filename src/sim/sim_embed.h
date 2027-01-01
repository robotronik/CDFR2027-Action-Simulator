/*
 * C API for embedding the CDFR action simulator inside a host process
 * (Unity native plugin). The host owns the match loop: it calls
 * sim_embed_step() at 50 Hz and reads the state through the getters below.
 * Coordinates are millimetres and degrees, matching the robot program.
 */
#ifndef SIM_EMBED_H
#define SIM_EMBED_H

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32)
#define SIM_EMBED_API __declspec(dllexport)
#else
#define SIM_EMBED_API __attribute__((visibility("default")))
#endif

typedef struct SimVec2 {
    double x;
    double y;
} SimVec2;

typedef struct SimPathPoint {
    double x;
    double y;
    double a;
} SimPathPoint;

typedef struct SimStone {
    double x;
    double y;
    double a;
    int heightLevel;
    int vertical;
    int carrying;
    int kind;  /* 0 quarry, 1 loose, 2 wall, 3 tower, 4 carried */
    int zone;  /* quarry/wall/tower index; gripper face for carried stones */
    int slot;  /* index within the container or gripper face */
} SimStone;

typedef struct SimRobotInfo {
    double robot_x;
    double robot_y;
    double robot_a;
    double target_x;
    double target_y;
    double target_a;
    double vel_x;
    double vel_y;
    double vel_a;
    double opponent_x;
    double opponent_y;
    double opponent_a;
    double elapsed_ms;
    int state;      /* RobotState: 0 Init, 1 Calibration, 2 WaitStart, 3 Run, 4 Fin, 5 Manual, 6 Test */
    int color_team; /* 0 None, 1 Blue, 2 Yellow */
    int mast_status;
    int calibration_age;
    int mode; /* 0 Run, 1 Pause, 2 Stop */
    int tick;
    int finished;
} SimRobotInfo;

/* Lifecycle. sim_embed_create() returns 1 on success, 0 on failure. */
SIM_EMBED_API int sim_embed_create(void);
SIM_EMBED_API void sim_embed_destroy(void);

/* Advance the match by one 50 Hz tick. Returns 1 while running (including
 * pause), 0 when stopped/finished or when no simulator exists. */
SIM_EMBED_API int sim_embed_step(void);

/* Write API: match control and direct world edits (call between ticks). */
SIM_EMBED_API int sim_embed_start(void);
SIM_EMBED_API int sim_embed_pause(void);
SIM_EMBED_API int sim_embed_stop(void);
SIM_EMBED_API int sim_embed_set_opponent(double x, double y, double a);
SIM_EMBED_API int sim_embed_set_robot_color(int color);
/* Write a loose/table stone pose back into the robot's table state (the mat is
 * disabled in the simulator). Only kinds 1 (loose), 2 (wall) and 3 (tower) are
 * accepted. Coordinates match SimStone: millimetres and degrees. */
SIM_EMBED_API int sim_embed_set_stone(int kind, int zone, int slot, double x, double y,
                                      double a);

/* Read API. Getters return the total count; buffers are filled up to capacity. */
SIM_EMBED_API int sim_embed_get_info(SimRobotInfo* out);
SIM_EMBED_API int sim_embed_get_stones(SimStone* out, int capacity);
SIM_EMBED_API int sim_embed_get_path(SimPathPoint* out, int capacity, int* found,
                                     double* length_mm);
SIM_EMBED_API int sim_embed_obstacle_count(void);
SIM_EMBED_API int sim_embed_get_obstacle(int index, int* kind, SimVec2* corners,
                                         int max_corners);
/* Newline-separated robot program log; valid until the next call. */
SIM_EMBED_API const char* sim_embed_get_log(void);

/* Debug sound events from the robot program (its debugSound::play() calls, e.g.
 * "start.wav", "end.wav", "shutdown.wav"). Copies and removes the oldest pending
 * name into out and returns 1; returns 0 when the queue is empty or out is too
 * small. The host should drain the queue every frame and play matching clips. */
SIM_EMBED_API int sim_embed_pop_sound(char* out, int capacity);

#ifdef __cplusplus
}
#endif

#endif /* SIM_EMBED_H */
