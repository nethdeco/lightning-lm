# Plot the keyframe trajectories of the yako Mid-360 mapping run.
# traj_lio.txt = LIO (before loop closure), traj_opt.txt = after loop closure
# (TUM format: t x y z qx qy qz qw, IMU/body frame, one row per keyframe).
#
# Run from this folder:
#   gnuplot plot_traj.gp                    writes trajectory.png, then opens the 4 plots in
#                                           interactive windows; press Enter in the terminal to exit
#   gnuplot -e "gui=0" plot_traj.gp         only trajectory.png
#   gnuplot -e "dir='../../data/other_map'" plot_traj.gp    another map folder
#   gnuplot -e "term='wxt'" plot_traj.gp    other interactive terminal (default qt; also x11)
#
# Mouse in the interactive windows (zoom / pan work per window; gnuplot cannot
# zoom inside a multiplot, so each plot gets its own window):
#   right-click, move, right-click   zoom into the rectangle
#   mouse wheel                      scroll up / down; Shift+wheel left / right;
#                                    Ctrl+wheel zoom in / out
#   p / n                            previous / next zoom level
#   u                                unzoom (back to the full plot)
#   a                                autoscale
#   g                                toggle grid
#   left-click                       copy the coordinates under the mouse (shown at the bottom)

if (!exists("dir"))  dir  = '../../data/yako_livox_map'
if (!exists("gui"))  gui  = 1
if (!exists("term")) term = 'qt'
lio = dir.'/traj_lio.txt'
opt = dir.'/traj_opt.txt'

stats opt using 1 nooutput
t0 = STATS_min
n  = STATS_records

# speed between consecutive keyframes (uses the previous row; reset before each plot)
spd(t,x,y) = (v = (prev_t == prev_t) ? sqrt((x-prev_x)**2+(y-prev_y)**2)/(t-prev_t) : NaN, prev_t = t, prev_x = x, prev_y = y, v)

# ---------------------------------------------------------------------------
# The four plots, each as a macro (settings + plot command), used for the PNG
# multiplot and for the interactive windows.
# ---------------------------------------------------------------------------
top_view = "reset; set grid; set size ratio -1; \
  set title 'Top view (map frame)'; set xlabel 'x [m]'; set ylabel 'y [m]'; \
  set key below horizontal box; \
  plot lio using 2:3 with lines lw 3 lc rgb '#bbbbbb' title 'LIO (traj\\_lio)', \
       opt using 2:3 with linespoints lw 1.5 pt 7 ps 0.4 lc rgb '#1f77b4' title 'after loop closure (traj\\_opt)', \
       opt every ::0::0 using 2:3 with points pt 5 ps 2 lc rgb '#2ca02c' title 'start', \
       opt every ::(n-1)::(n-1) using 2:3 with points pt 9 ps 2.2 lc rgb '#d62728' title 'end'"

height = "reset; set grid; \
  set title 'Height z over time'; set xlabel 'time [s]'; set ylabel 'z [m]'; \
  set key inside top left vertical box opaque; \
  plot lio using ($1-t0):4 with lines lw 3 lc rgb '#bbbbbb' title 'LIO', \
       opt using ($1-t0):4 with linespoints lw 1.5 pt 7 ps 0.4 lc rgb '#1f77b4' title 'after loop closure'"

# loop-closure correction = |opt - lio| per keyframe (same timestamps in both files)
correction = "reset; set grid; \
  set title 'Loop-closure correction |traj\\_opt - traj\\_lio|'; set xlabel 'time [s]'; set ylabel 'correction [cm]'; \
  set key inside top left vertical box opaque; \
  plot '< paste '.opt.' '.lio using ($1-t0):(100*sqrt(($2-$10)**2+($3-$11)**2)) with lines lw 4 lc rgb '#ff7f0e' title 'horizontal', \
       '' using ($1-t0):(100*abs($4-$12)) with lines lw 2 lc rgb '#9467bd' title 'vertical'"

# long flat steps = long gaps between keyframes (robot slow or standing)
speed = "reset; set grid; \
  set title 'Speed between keyframes (traj\\_opt)'; set xlabel 'time [s]'; set ylabel 'speed [m/s]'; set key off; \
  prev_t = NaN; prev_x = NaN; prev_y = NaN; \
  plot opt using ($1-t0):(spd($1,$2,$3)) with steps lw 2 lc rgb '#17becf'"

# ---------------------------------------------------------------------------
# 1. PNG with all four plots
# ---------------------------------------------------------------------------
set terminal pngcairo size 1600,1200 enhanced font 'DejaVu Sans,11'
set output 'trajectory.png'
set multiplot layout 2,2 title sprintf("lightning-lm, yako Livox Mid-360 bag 12\\_8: %d keyframes", n) font ',14'
eval top_view
eval height
eval correction
eval speed
unset multiplot
set output
print "written: trajectory.png"

if (!gui) exit

# ---------------------------------------------------------------------------
# 2. Interactive windows, one per plot (zoom / pan with the mouse)
# ---------------------------------------------------------------------------
# no 'persist': the windows close when gnuplot exits (zoom only works while it runs)
eval sprintf("set terminal %s 0 size 900,800 enhanced title 'Top view'", term)
eval top_view
eval sprintf("set terminal %s 1 size 900,500 enhanced title 'Height'", term)
eval height
eval sprintf("set terminal %s 2 size 900,500 enhanced title 'Loop-closure correction'", term)
eval correction
eval sprintf("set terminal %s 3 size 900,500 enhanced title 'Speed'", term)
eval speed

pause -1 "Zoom: right-click twice / Ctrl+wheel, unzoom: u, pan: wheel / Shift+wheel. Press Enter here to exit. "
