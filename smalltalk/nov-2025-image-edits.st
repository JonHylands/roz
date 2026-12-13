!Robot methodsFor: 'running' stamp: 'Jon 11/14/2025 11:02' prior: 37574077!
setupToRun

	self log: '#########################################'.
	self log: 'ROZ - Starting run for demo.'.
	[
		interface isNil
			ifTrue: [self connect].
		urcInterface isNil
			ifTrue: [self setupUrcInterface].

		500 milliSeconds wait.
		self log: 'About to stand'.
		self transitionTo: self class standingPose.
		self log: 'Standing'.
		self sensorManager locationManager initialize.
		self pause] on: Error do: [:ex |
			| stream |
			stream := (String new: 1000) writeStream.
			ex printVerboseOn: stream.
			self
				log: 'ERROR: ', ex description;
				log: (stream contents copyReplaceAll: String cr with: String lf)]
! !
!RozLeg methodsFor: 'inverse kinematics' stamp: 'Jon 11/14/2025 13:10' prior: 37151775!
doLegIK: request

	| answer x y z coxaJoint femurJoint tibiaJoint trueX im d1 d2 q1 q2 piDiv2 |
	answer := IKSolution new.
	x := xSign * (endPosition x + gaitGenerator endPosition x + request x).
	y := ySign * (endPosition y + gaitGenerator endPosition y + request y).
	z := endPosition z + gaitGenerator endPosition z + request z.

	"First, make this a 2DOF problem, by solving coxa."
	coxaJoint := self coxaJoint.
	femurJoint := self femurJoint.
	tibiaJoint := self tibiaJoint.
	answer coxa: (coxaJoint angleToPosition: (x arcTan: y)).
	trueX := ((x squared + y squared) sqrt) rounded - coxaJoint length.
	im := ((trueX squared + z squared) sqrt) rounded.  "length of imaginary leg"

      "get femur angle above horizon..."
      q1 := (z arcTan: trueX) negated.
      d1 := femurJoint length squared - tibiaJoint length squared + im squared.
      d2 := 2 * femurJoint length * im.
      q2 := ((d1 asFloat / d2) clampLow: -1.0 high: 1.0) arcCos.
      answer femur: (femurJoint angleToPosition: q1 + q2).

      "and tibia angle from femur..."
      d1 := femurJoint length squared - im squared + tibiaJoint length squared.
      d2 := 2 * tibiaJoint length * femurJoint length.
      piDiv2 := Float pi / 2.
      answer tibia: (tibiaJoint angleToPosition: q2 - piDiv2).

	^answer
! !

