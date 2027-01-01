/* Queue of debug sounds played by the imported robot program.
 *
 * The robot's debugSound::play() calls are recorded here instead of spawning
 * SoX. The standalone simulator only logs them; the Unity host drains the queue
 * through sim_embed_pop_sound() and plays its own audio clips.
 */
#ifndef SIM_DEBUG_SOUND_H
#define SIM_DEBUG_SOUND_H

#ifdef __cplusplus
extern "C" {
#endif

/* Forget every queued sound (a new match starts with an empty queue). */
void sim_debug_sound_clear(void);

/* Copy and remove the oldest queued sound name (e.g. "start.wav") into out.
 * Returns 1 when a name was written, 0 when the queue is empty or out is too
 * small for the next name. */
int sim_debug_sound_pop(char* out, int capacity);

#ifdef __cplusplus
}
#endif

#endif /* SIM_DEBUG_SOUND_H */
