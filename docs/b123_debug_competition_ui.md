# B123 competition-oriented native debug UI
The configured team is always displayed, even with no valid tower.
Show current observed R/B/T sequence, independent structure status, and
source; if historical full type differs, show it explicitly as a reference.
RRT/BBT/RBT/BRT are sequences, not ownership. BT/RT/RR/BB/RB/BR can be
partial chains; do not certify missing slots as empty. A full geometry
with unknown direction still has unknown ownership. Current owner and
flip suggestions reuse the existing strict V3 team preview fields.
Historical/conditional results are references, not current flip advice.
Multiple towers retain individual labels; sidebar lists at most three IDs.
Removed the lower-right single-cube pose inset (XYZ and axes) only;
tower pose diagnostics, material rows, box geometry, tracking, PnP,
size measurements, and action authorization are unchanged.
Team is selected through configs/bringup/b56_r9.yaml team_color.
