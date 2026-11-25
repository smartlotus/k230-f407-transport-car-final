#ifndef TRANSPORT_HOST_WORKCELL_H
#define TRANSPORT_HOST_WORKCELL_H

#include "manip_provider.h"
#include "ports.h"

/* Host model of the arm and the materials, ported from the frozen mission_host.c fixture.
 * It is also the ManipProvider implementation: sense() turns the newest V observation
 * into the evidence the mission needs. Instantaneous motion, no chassis model. */
extern const ManipProvider host_workcell_provider;

void HostWorkcell_Reset(void);
int  HostWorkcell_SetFault(const char *name);   /* "" clears; 0 on an unknown name */
/* Test hook: place the simulated arm at an arbitrary pose (M3-3 self-check). */
void HostWorkcell_SetPose(float yaw_deg, float lift_mm, float slide_mm, float gap_mm);
/* M3-4: gimbal angle the model starts from (arm.stow_theta_deg); ignored once
 * a command has been applied. */
void HostWorkcell_SetStowTheta(float deg);
void HostWorkcell_Counts(unsigned *pickups, unsigned *drops);
bool HostWorkcell_ArmCommand(const ArmCommand *command);
bool HostWorkcell_ArmRead(ArmFeedback *out);
/* M1-7 replay injection: armed != 0 makes sense() return ok/ev instead of the
 * cell model. armed == 0 restores normal behavior. */
void HostWorkcell_ReplaySense(int armed, int ok, const ManipEvidence *ev);

#endif
