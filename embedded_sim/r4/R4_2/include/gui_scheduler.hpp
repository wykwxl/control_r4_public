#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
// Rendering decisions only. No reference, dynamics, clock rewriting, or step skipping.
class GuiScheduler {
 double interval,next_wall=0,next_sim=0,last_render_wall=-1;
 bool legacy;
 public:
 explicit GuiScheduler(int fps,bool legacy_schedule=false):interval(1./fps),legacy(legacy_schedule){
  if(fps!=15&&fps!=20&&fps!=30&&fps!=60)throw std::invalid_argument("render-fps must be 15/20/30/60");
 }
 bool due(double sim,double active_wall){
  if(!std::isfinite(sim)||!std::isfinite(active_wall)||sim<0||active_wall<0)throw std::invalid_argument("Invalid scheduling time");
  if(legacy){if(sim+1e-12<next_sim)return false;next_sim+=interval;return true;}
  if(active_wall+1e-12<next_wall)return false;
  // Catch up physics first. A 250 ms maximum image gap also preserves UI feedback
  // when a machine cannot physically reach realtime. It never changes any step.
  if(sim+.001<active_wall&&last_render_wall>=0&&active_wall-last_render_wall<.25)return false;
  last_render_wall=active_wall;next_wall=active_wall+interval;return true;
 }
 // Async drawing cannot block this producer. Publish the latest complete
 // physics state at the cap even when 1kHz logging falls behind realtime.
 // Retain the old catch-up policy only for synchronous OpenGL calls.
 bool snapshot_due(double active_wall){return due(active_wall,active_wall);}
};
