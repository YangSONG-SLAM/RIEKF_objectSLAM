# RIEKF_objectSLAM (RA-L 2022): right invariant EKF for object based SLAM, GNU Octave.
#
# Build:  docker build -t riekf:demo .
# Run:    docker run --rm riekf:demo
#   Runs 50 Monte-Carlo trials of RI-EKF, Std-EKF and Ideal-EKF on the bundled
#   Simulation/data.mat, compares RMSE and NEES with Table I of the paper, draws
#   the figures of the authors' main.m and prints "[demo] RESULT: PASS|FAIL".
# Keep the results:  mkdir out && chmod a+w out; add -v "$PWD/out:/out" -e OUT_DIR=/out
# Other trials:      add -e FIRST=51 -e LAST=100
#   Trials 1-50 print FAIL: one of 30 values is 25.8 % from Table I (limit 25 %).
#   Trials 51-100 and 101-150 print PASS.
# CPU only; no GPU, no ROS, no MATLAB licence.
FROM gnuoctave/octave:9.4.0

COPY Math /opt/riekf/Math
COPY Simulation /opt/riekf/Simulation
COPY docker /opt/riekf/docker

RUN useradd --create-home demo
USER demo
WORKDIR /home/demo
CMD ["/opt/riekf/docker/run_demo.sh"]
