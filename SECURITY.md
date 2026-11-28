# Security and safety defects

This is a safety-node stack. A defect can be a security hole, a safety defect, or both. Report
either kind through GitHub private vulnerability reporting: open the repository's **Security**
tab and choose **Report a vulnerability**. Do not open a public issue for a defect that lets a
frame be accepted that should be rejected, a node leave its safe state, or a parser read or write
outside its buffer.

Please include the commit or release, the configuration (`config/opensafety.yaml` keys that
differ from the default, number of SN instances, SCM on or off), the frame or input bytes if
there are any, and the observed and expected behaviour. A failing test or a seed for the fuzz
driver (`make fuzz FUZZ_SEED=...`) is the best report.

The maintainers aim to acknowledge a report within a week and to say whether it is accepted.
Supported versions: the latest release and `main`.

Status reminder: the stack is host-tested and interop-tested. It is not certified and no safety
integrity level is claimed (see README, "Status").
