/* God-mode commands queued by the API thread and applied on the main loop. */
#ifndef SIM_GOD_H
#define SIM_GOD_H

class Robot;

enum sim_god_type {
    SIM_GOD_OPPONENT = 0,
    SIM_GOD_SENSOR,
    SIM_GOD_QUARRY,
    SIM_GOD_LOOSE,
    SIM_GOD_WALL,
    SIM_GOD_TOWER,
};

struct sim_god_cmd {
    int type;
    int index;
    int value;
    double x;
    double y;
    double a;
};

enum sim_god_mode {
    SIM_GOD_RUN = 0,
    SIM_GOD_PAUSE,
    SIM_GOD_STOP,
};

bool sim_god_push(const sim_god_cmd& cmd);
void sim_god_apply(Robot* robot);
void sim_god_set_mode(int mode);
void sim_god_reset(void);
int sim_god_mode(void);
void sim_god_request_start(void);
bool sim_god_take_start_request(void);

#endif /* SIM_GOD_H */
