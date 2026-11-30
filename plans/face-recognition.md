# Named face recognition for Nira

Let an operator enroll a consenting person under a supplied display name and
let Nira recognize that person after they return or the robot restarts. Process
faces locally. Use `<display_name>` in public examples and synthetic identities
in automated tests.

## Implementation

1. **Extract a face embedding.** Reuse the image stream from `nira_camera`
   and the selected YuNet detection in `nira_perception_face`. Map the box and
   all five facial landmarks back to the original frame before using OpenCV
   SFace to align the face and extract its embedding. Pin the recognition
   model revision, document the checksum and license, and support offline startup.
2. **Enroll and forget a person.** Add an `EnrollFace` ROS action that accepts
   a display name, reports capture progress, and returns a stable person ID.
   Collect several sharp, sufficiently large samples of the same face with
   modest pose variation. Require exactly one visible face throughout capture.
   Discard the pending enrollment if the track is lost or changes, another
   face appears, or the operator cancels. Add a `ForgetPerson` service to
   delete a person and their samples by ID.
3. **Store the enrollment.** Use SQLite in a user-private state directory
   outside the checkout. Save the person ID, display name, model version, and
   embeddings in one transaction. Keep camera frames in memory. Require
   re-enrollment if a model change makes stored embeddings incompatible.
4. **Recognize the tracked face.** Publish a separate `FaceIdentity`
   observation with the source timestamp, temporary track ID, recognition
   state, and the matched person ID and display name when known. Use cosine
   similarity, a minimum score, separation from any competing person, and
   agreement across successive observations. Report `unknown` for inconclusive
   matches and clear the identity when the track is lost. Run recognition at
   a configurable rate so head tracking can continue between identity updates.

## Verification

- **Automated tests.** Use synthetic embeddings and a temporary database.
  Exercise enrollment, cancellation without partial records, persistence after
  restart, deletion, model incompatibility, ambiguous matches, and track changes.
- **Desktop preview.** Enroll one participant and restart the node. Show an
  unenrolled participant first and verify `unknown`. Have the enrolled person
  return and verify their display name. Check that the identity clears or stays
  with the correct track as participants cross or leave the frame.
- **Raspberry Pi 5.** Follow the [resource-limited build and test guide](../nira_doc/BUILD_AND_TEST.md).
  Measure recognition latency and tracking responsiveness with the head camera.
  Tune the threshold and recognition rate using separate return visits and
  unenrolled participants under representative lighting.
