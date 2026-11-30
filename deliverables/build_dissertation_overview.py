from docx import Document
from docx.shared import Inches, Pt
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from pathlib import Path

root = Path(__file__).resolve().parents[1]
out = root / 'deliverables' / 'Dissertation_Overview_20261129.docx'
d = Document()
s = d.sections[0]
s.top_margin = s.bottom_margin = Inches(.75)
s.left_margin = s.right_margin = Inches(.85)
styles = d.styles
styles['Normal'].font.name = 'Aptos'
styles['Normal'].font.size = Pt(10.5)
styles['Normal'].paragraph_format.space_after = Pt(6)
for name, size in [('Title', 22), ('Heading 1', 14), ('Heading 2', 11)]:
    styles[name].font.name = 'Aptos Display'
    styles[name].font.size = Pt(size)
    styles[name].font.color.rgb = __import__('docx').shared.RGBColor(0,0,0)

def para(t, style=None): d.add_paragraph(t, style)
def head(t): d.add_heading(t, 1)
def fig(path, caption, width=6.7):
    p=d.add_paragraph(); p.alignment=WD_ALIGN_PARAGRAPH.CENTER
    p.add_run().add_picture(str(path), width=Inches(width))
    c=d.add_paragraph(caption); c.alignment=WD_ALIGN_PARAGRAPH.CENTER
    c.runs[0].italic=True; c.runs[0].font.size=Pt(9)

d.add_paragraph('Dissertation Overview', 'Title')
para('Reproducible underwater vehicle simulation for path planning, guidance and control')
para('29 November 2026  |  Draft for supervisor discussion')
para('This overview describes the dissertation scope, its evidence base and the planned submission. The principal contribution is an integrated, traceable simulation and evaluation workflow. Results are interpreted within the stated model, scenarios and validation boundaries.')

head('1  Research problem and motivation')
para('Underwater navigation methods are commonly evaluated in simulation, but comparisons become hard to interpret when vehicle assumptions, environmental conditions, controller settings and acceptance criteria are scattered across code and reports. This research brings those elements into one reproducible workflow so that both successful and failed runs can be examined against the same declared conditions.')
head('2  Research objectives')
for x in ['Build a modular simulation workflow linking scenarios, vehicle and environment models, planning, guidance, control and evidence capture.', 'Evaluate route geometry together with actual closed-loop motion, tracking error, obstacle clearance and terminal arrival.', 'Preserve configurations, trajectories, acceptance outcomes and representative figures so conclusions can be audited and reproduced.']:
    d.add_paragraph(x, 'List Bullet')
head('3  System architecture')
para('The architecture links four component groups: mission and planning, feedback control and thrust allocation, dynamics integration, and the simulator that hosts the world. The original dissertation system data-flow figure below shows the actual command and feedback path, including its transport and evidence records.')
fig(root/'deliverables/system_data_flow.png','Figure 1. Closed-loop system architecture adapted directly from the dissertation TikZ source. The returned state feeds the next guidance step; command and state logs support audit.',5.9)
para('The mission process supplies a known map, start and goal, then produces a reference path and tracking target. The controller requests surge force X and pitch moment M; allocation converts these into bounded upper and lower thruster commands. ROS 2 topics carry commands and state for the Gazebo visualisation path. An append-only JSONL command file and WebSocket gateway connect the trial process to the xdyn solver.')
para('The gateway checks command order, timestamps and freshness before applying thrust. It also checks step timing and state continuity; stale commands lead to zero thrust rather than reuse. Accepted solver replies are written to transaction and state logs and returned as feedback. The Gazebo pose visualises solver state; the recorded dynamics and acceptance checks determine the experimental result.')
head('4  Vehicle dynamics and environmental modeling')
para('The submitted model is three degree of freedom. A compact statement of its motion model is:')
p=d.add_paragraph('η̇ = J(η)ν + v₍current₎     ;     Mν̇ + C(ν)ν + D(ν)ν + g(η) = τ', 'Quote')
para('Here η denotes position and attitude coordinates, ν body-frame velocity, M inertia, C velocity coupling, D damping, g restoring effects and τ actuator input. The current term represents environmental drift in the kinematics. Parameter values are synthetic and support controlled algorithm assessment, not vehicle-specific calibration.')
head('5  Path planning, guidance and control')
para('The S4 demonstration compares a raw grid A* route (A), a safe shortcut (B), optional smoothing (C), and a separate candidate with a 4 m level terminal segment (D). The fixed G12 feedback controller then tracks each reference. This exposes a practical distinction: geometric smoothness alone does not guarantee lower closed-loop tracking error.')
fig(root/'deliverables/s4_planning_demonstration_20261118/01_s4_geometry_paths.png','Figure 2. S4 map and four planned references. All planned paths retain at least 1.5 m clearance.')
head('6  Verification methodology')
para('Verification combines automated regression tests, fixed scenario definitions, repeated runs, quantitative acceptance thresholds, and archived raw records. Each claim is tied to its own software snapshot, backend and denominator. The formal real-backend matrix records 53/54 trials; the S4 candidate has separate Python and selected GUI evidence.')
head('7  Current results and representative experiments')
para('A frozen baseline has 847 passing tests recorded in JUnit evidence. A local checkpoint archived 2,486 artifact files. These are historical evidence counts, not a claim that the current head was retested. In S4/F0/P0 Python runs, shortcut B reached the target in 52.45 s versus 132.90 s for raw A*, and reduced RMS path error from 0.1950 m to 0.0837 m. Smoothing C reduced the discrete geometric turn but yielded 0.1716 m RMS error and 59.10 s arrival under the fixed controller.')
fig(root/'deliverables/s4_planning_demonstration_20261118/02_s4_f0_python_closed_loop.png','Figure 3. Actual 3-DOF closed-loop trajectories and path-error samples for the F0/P0 comparison.')
para('Expanded testing of B passed the F0 and F1 Python cases but failed all six F2 cases at terminal approach. Candidate D passed 18/18 independent Python cases and five selected GUI pilots. Those pilots do not constitute a complete 18-case S4 real-backend matrix.')
fig(root/'deliverables/s4_planning_demonstration_20261118/03_s4_f2_terminal_failure_comparison.png','Figure 4. Retained F2/P0 terminal failure for B and passing D candidate under the frozen controller.')
head('8  Limitations')
para('The vehicle parameters are synthetic; the submitted dynamics are 3-DOF; scenarios are static; and neither pool testing nor physical-vehicle validation has been completed. The evidence supports conclusions about this specified simulation workflow. Transfer to a particular vehicle or dynamic underwater setting remains untested.')
head('9  Ongoing work and dissertation boundary')
para('Event-triggered local route repair and arrival-time uncertainty remain active project investigations. They are outside the planned submitted dissertation evidence. Any later project improvements will be documented separately unless they are explicitly incorporated and revalidated before submission.')
head('10  Completion plan and outputs')
para('The first full dissertation draft is planned by 5 December 2026. Final revision and submission are planned before January 2027, subject to confirmation of the university’s official deadline. Planned outputs are the dissertation, selected figures and tables, an indexed validation record, and the associated reproducible software and artifact archive.')
head('Figure and evidence sources')
para('System data-flow source: docs/dissertation/figures/system_data_flow.tex. S4 figure package: deliverables/s4_planning_demonstration_20261118/. Frozen test evidence: artifacts/terminal_approach_final_tests.xml. Archive checkpoint: docs/artifact_backup_20260929_checkpoint1.md. Formal results and scope: docs/dissertation_draft_20261123/technical_draft.md.')
d.save(out)
print(out)
