SystemOrganization addCategory: #'Roz-Robot'!
SystemOrganization addCategory: #'Roz-Navigation'!
SystemOrganization addCategory: #'Roz-Sensors'!
SystemOrganization addCategory: #'Roz-Bus'!
SystemOrganization addCategory: #'Roz-URC'!
SystemOrganization addCategory: #'Roz-Support'!

Error subclass: #BusError
	instanceVariableNames: 'code'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Bus'!

!BusError class methodsFor: 'instance creation' stamp: 'Jon 4/22/2023 12:10'!
on: errorCode

	^self new
		setCode: errorCode;
		yourself! !

!BusError methodsFor: 'accessing' stamp: 'Jon 4/22/2023 12:41'!
code

	^code! !

!BusError methodsFor: 'testing' stamp: 'Jon 4/22/2023 12:42'!
isTimeout

	^code == 0! !

!BusError methodsFor: 'accessing' stamp: 'Jon 4/22/2023 12:17'!
messageText

	^self class name, '(', code printString, '): ', super messageText! !

!BusError methodsFor: 'private' stamp: 'Jon 4/22/2023 12:11'!
setCode: anInteger

	code := anInteger! !

Collection subclass: #RingBuffer
	instanceVariableNames: 'contents startIndex nextSlot endIndex'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Support'!

!RingBuffer class methodsFor: 'instance creation' stamp: 'JON 12/24/2000 08:48'!
new

	^self error: 'Use #new: to build Ring Buffers...'! !

!RingBuffer class methodsFor: 'instance creation' stamp: 'JON 12/24/2000 08:48'!
new: size

	^super new setSize: size! !

!RingBuffer class methodsFor: 'test cases' stamp: 'Jon 4/22/2023 11:58'!
test01
	"FSRingBuffer test01"

	| new |
	new := RingBuffer new: 10.
	1 to: 13 do: [:index | new addLast: index].
	new last: 5 do: [:each | Transcript cr; show: each printString]! !

!RingBuffer class methodsFor: 'test cases' stamp: 'Jon 11/27/2023 18:02'!
test02
	"RingBuffer test02"

	| new |
	new := RingBuffer new: 10.
	1 to: 13 do: [:index | new addLast: index].
	^new average asFloat! !

!RingBuffer class methodsFor: 'test cases' stamp: 'Jon 11/27/2023 18:06'!
test03
	"RingBuffer test03"

	| new |
	new := RingBuffer new: 10.
	1 to: 13 do: [:index | new add: index].
	^new isEmpty! !

!RingBuffer methodsFor: 'adding' stamp: 'Jon 10/31/2023 19:10'!
add: anObject

	^self addLast: anObject! !

!RingBuffer methodsFor: 'adding' stamp: 'Jon 1/29/2001 00:05'!
addLast: anObject

	| firstTime |
	firstTime := false.
	endIndex isNil
		ifTrue: [
			startIndex := 1.
			endIndex := 0.
			firstTime := true.].
	endIndex := endIndex \\ contents size + 1.
	contents at: endIndex put: anObject.
	endIndex = startIndex & firstTime not
		ifTrue: [startIndex := startIndex \\ contents size + 1]! !

!RingBuffer methodsFor: 'enumerating' stamp: 'Jon 10/31/2023 19:07'!
do: aBlock

	| intervals |
	"Can't use #isEmpty here, since it calls #do:"
	self size = 0
		ifTrue: [^self].

	intervals := endIndex >= startIndex
		ifTrue: [Array with: (startIndex to: endIndex)]
		ifFalse: [Array with: (startIndex to: contents size) with: (1 to: endIndex)].

	intervals do: [:each |
		each do: [:eachIndex |
			aBlock value: (contents at: eachIndex)]]! !

!RingBuffer methodsFor: 'accessing' stamp: 'JON 12/24/2000 10:17'!
first

	self isEmpty
		ifTrue: [self error: 'Ring Buffer is empty.'].

	^contents at: startIndex! !

!RingBuffer methodsFor: 'testing' stamp: 'Jon 11/27/2023 18:07'!
isEmpty

	^self size = 0! !

!RingBuffer methodsFor: 'accessing' stamp: 'JON 1/20/2001 08:58'!
last

	self isEmpty
		ifTrue: [self error: 'Ring Buffer is empty.'].

	^contents at: endIndex! !

!RingBuffer methodsFor: 'enumerating' stamp: 'Jon 1/29/2001 00:07'!
last: count do: aBlock
	| intervals first size |
	"Iterate over the last count items in the receiver."

	self isEmpty | (count = 0)
		ifTrue: [^self].

	size := self size.
	count >= size
		ifTrue: [^self do: aBlock].

	first := endIndex - count + 1.
	first < 1
		ifTrue: [first := size + first].

	intervals := first > endIndex
		ifTrue: [Array with: (first to: size) with: (1 to: (count - (size - first + 1)))]
		ifFalse: [Array with: (first to: first + count - 1)].

	intervals do: [:each |
		each do: [:eachIndex |
			aBlock value: (contents at: eachIndex)]]

! !

!RingBuffer methodsFor: 'private' stamp: 'JON 1/20/2001 09:07'!
makeEmpty

	startIndex := nil.
	endIndex := nil! !

!RingBuffer methodsFor: 'private' stamp: 'JON 12/24/2000 10:12'!
setSize: size

	contents := Array new: size.
	self makeEmpty! !

!RingBuffer methodsFor: 'accessing' stamp: 'Jon 10/31/2023 19:14'!
size

	^startIndex isNil
		ifTrue: [0]
		ifFalse: [
			endIndex >= startIndex
				ifTrue: [endIndex - startIndex + 1]
				ifFalse: [contents size - startIndex + endIndex + 1]]! !

Object subclass: #BioloidInterface
	instanceVariableNames: 'serialPort'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Bus'!

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 10/8/2023 12:19'!
axGoalPosition

	^30! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 12/21/2023 13:25'!
axId

	^3! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 12/21/2023 13:22'!
axLed

	^25! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 10/8/2023 12:19'!
axMovingSpeed

	^32! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 10/23/2023 16:23'!
axPing

	^1! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 10/8/2023 12:19'!
axPresentPosition

	^36! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 12/22/2023 08:51'!
axPresentTemperature

	^43! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 10/8/2023 12:19'!
axReadData

	^2! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 10/8/2023 12:20'!
axSyncWrite

	^131! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 10/8/2023 12:20'!
axWriteData

	^3! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 10/8/2023 12:21'!
bioloidFrameLength

	^33! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 10/8/2023 12:20'!
bioloidShift

	^3! !

!BioloidInterface class methodsFor: 'accessing' stamp: 'Jon 11/6/2023 14:25'!
isOnRobot

	^Smalltalk os platformSubtype ~= 'x86_64'! !

!BioloidInterface class methodsFor: 'instance creation' stamp: 'Jon 10/8/2023 14:16'!
on: portName

	^self new
		portName: portName;
		yourself! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 10/8/2023 12:23'!
packetErrorAngleLimit

	^16r2! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 10/8/2023 12:22'!
packetErrorChecksum

	^16r10! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 10/8/2023 12:23'!
packetErrorInputVoltage

	^16r1! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 10/8/2023 12:21'!
packetErrorInstruction

	^16r40! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 10/8/2023 12:23'!
packetErrorNone

	^16r0! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 10/8/2023 12:22'!
packetErrorOverheating

	^16r4! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 10/8/2023 12:22'!
packetErrorOverload

	^16r20! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 10/8/2023 12:22'!
packetErrorRange

	^16r8! !

!BioloidInterface class methodsFor: 'constants' stamp: 'Jon 10/8/2023 12:21'!
packetErrorReserved

	^16r80! !

!BioloidInterface class methodsFor: 'accessing' stamp: 'Jon 11/6/2023 14:33'!
portName

	^self isOnRobot
		ifTrue: ['/dev/ttyACM0']
		ifFalse: ['/dev/ttyACM0']! !

!BioloidInterface methodsFor: 'special behavior' stamp: 'Jon 10/14/2023 18:25'!
calculateSliceFactorsFor: numberOfCycles

	| end curve sum |
	end := Float pi * 2.
	curve := (0.0 to: end by: (end / numberOfCycles)) collect: [:each |
		(each cos negated + 1.0) / 2.0].
	sum := curve sum.
	^(curve collect: [:each | each / sum]) asOrderedCollection removeFirst; yourself! !

!BioloidInterface methodsFor: 'serial port' stamp: 'Jon 10/8/2023 14:17'!
close

	serialPort notNil
		ifTrue: [serialPort close].

	serialPort := nil! !

!BioloidInterface methodsFor: 'special behavior' stamp: 'Jon 10/16/2023 19:39'!
flush

	[serialPort readByteArray notEmpty] whileTrue: [(Delay forMilliseconds: 10) wait]! !

!BioloidInterface methodsFor: 'bus i/o' stamp: 'Jon 12/21/2023 13:49'!
ping: deviceId
	"Send a PING request to a device.
	Returns true if the device responds to the ping, false if there is a bus timeout.
	A BusError exception will be raised if there are any other failures."

	| result |
	result := [
		self sendPing: deviceId.
		(Delay forMilliseconds: 10) wait.
		self readStatusPacket] 
			on: BusError do: [:ex | ex return: ex].
	^result isError not! !

!BioloidInterface methodsFor: 'serial port' stamp: 'Jon 10/8/2023 14:16'!
portName: portName

	serialPort := SerialPort new
		baudRate: 1000000;
		openPort: portName;
		yourself! !

!BioloidInterface methodsFor: 'bus i/o' stamp: 'Jon 12/22/2023 08:01'!
readData: deviceId at: controlTableAddress size: length

	^self readData: deviceId at: controlTableAddress size: length timeout: 10! !

!BioloidInterface methodsFor: 'bus i/o' stamp: 'Jon 12/22/2023 08:04'!
readData: deviceId at: controlTableAddress size: length timeout: timeoutMs

	| checksum buffer bufferLength startTime |
	checksum := 255 - ((deviceId + 6 + controlTableAddress + length) \\ 256).
	buffer := WriteStream on: (ByteArray new: 20).
	buffer 
		nextPut: 255;
		nextPut: 255;
		nextPut: deviceId;
		nextPut: 4;  "length of this command."
		nextPut: self class axReadData;
		nextPut: controlTableAddress;
		nextPut: length;
		nextPut: checksum.
	serialPort readByteArray. "empty buffer"
	serialPort nextPutAll: buffer contents.
	"The response packet will be 6 bytes plus the asked data."
	bufferLength := length + 6.
	startTime := Time millisecondClockValue.
	buffer := #().
	[
		buffer := buffer isEmpty
			ifTrue: [serialPort readByteArray]
			ifFalse: [buffer, serialPort readByteArray].
		buffer size < bufferLength and: [(Time millisecondsSince: startTime) < timeoutMs]] whileTrue: [200 microSeconds wait].
	buffer size < bufferLength
		ifTrue: [^BusResult error: -1].
	(buffer at: 5) = 0
		ifFalse: [^BusResult error: (buffer at: 5)].
	^BusResult on: (buffer copyFrom: 6 to: buffer size - 1)
! !

!BioloidInterface methodsFor: 'bus i/o' stamp: 'Jon 10/16/2023 19:27'!
readOneByteRegister: deviceId at: controlTableAddress

	| result |
	result := self readData: deviceId at: controlTableAddress size: 1.
 	result isError
		ifTrue: [^(BusError on: result error) signal: 'Error reading one byte register: ', controlTableAddress printString, ' for device id ', deviceId printString].

	^result value first! !

!BioloidInterface methodsFor: 'bus i/o' stamp: 'Jon 10/23/2023 16:33'!
readStatusPacket

	| buffer bufferLength count |
	bufferLength := 6.
	buffer := ByteArray new: bufferLength.
	count := serialPort readInto: buffer startingAt: 1.
	^count = bufferLength
		ifTrue: [
			(buffer at: 5) = 0
				ifTrue: [BusResult on: 0]
				ifFalse: [BusResult error: (buffer at: 5)]]
		ifFalse: [BusResult error: -1]! !

!BioloidInterface methodsFor: 'bus i/o' stamp: 'Jon 10/16/2023 19:28'!
readTwoByteRegister: deviceId at: controlTableAddress

	| result |
	result := self readData: deviceId at: controlTableAddress size: 2.
 	result isError
		ifTrue: [^(BusError on: result error) signal: 'Error reading two byte register: ', controlTableAddress printString, ' for device id ', deviceId printString].

	^result value uint16At: 1! !

!BioloidInterface methodsFor: 'bus i/o' stamp: 'Jon 10/23/2023 16:45'!
scanBus

	| result |
	result := Dictionary new.
	(1 to: 150) do: [:each | 
		(self ping: each)
			ifTrue: [
				| model |
				model := self readData: each at: 0 size: 2.
				result at: each put: model]].
	^result! !

!BioloidInterface methodsFor: 'bus i/o' stamp: 'Jon 10/23/2023 16:31'!
sendPing: deviceId

	| length checksum buffer |
	length := 2.
	checksum := deviceId + length + self class axPing.
	buffer := WriteStream on: (ByteArray new: 20).
	buffer 
		nextPut: 255;
		nextPut: 255;
		nextPut: deviceId;
		nextPut: length;
		nextPut: self class axPing;
		nextPut: 255 - (checksum \\ 256).
	serialPort nextPutAll: buffer contents.
! !

!BioloidInterface methodsFor: 'bus i/o' stamp: 'Jon 12/26/2023 11:56'!
syncWritePosition: servos

	| length checksum buffer |
"	Transcript cr; show: 'desired:   ', (servos collect: [:each | each desiredPosition]) printString."
	length := 4 + (servos size * 3).
	checksum := 254 + length + self class axSyncWrite + 2 + self class axGoalPosition.
	buffer := WriteStream on: (ByteArray new: length + 4).
	buffer 
		nextPut: 255;
		nextPut: 255;
		nextPut: 16rFE;
		nextPut: length;
		nextPut: self class axSyncWrite;
		nextPut: self class axGoalPosition;
		nextPut: 2.

	servos do: [:each |
		| low high |
		(each desiredPosition between: 0 and: 1023)
			ifFalse: [^(BusError on: -1) signal: 'SYNC_WRITE Error - device ', each id printString, ' desiredPosition out of range: ', each desiredPosition printString].
		buffer
			nextPut: each id;
			nextPut: (low := each desiredPosition bitAnd: 255);
			nextPut: (high := each desiredPosition bitShift: -8).
		checksum := checksum + each id + low + high].
	buffer nextPut: 255 - (checksum \\ 256).
	serialPort nextPutAll: buffer contents.! !

!BioloidInterface methodsFor: 'special behavior' stamp: 'Jon 11/26/2023 17:31'!
transition: servos to: newPositions in: numberOfCycles over: totalMilliseconds
	"Do a slow-in slow-out transition of the given collection of servos from
	their current positions to the positions given. The entire transition should
	take totalMilliseconds to run, in the given number of cycles."

	| currentPositions deltas sliceFactors cycleTime |
	self flush.
	Robot log: 'BioloidInterface >> #transition:to:in:over:'.
	Robot log: 'First #updateServoPositions:'.
	self updateServoPositions: servos.
	(servos detect: [:each | each position isNil] ifNone: [nil]) notNil
		ifTrue: [
			500 milliSeconds wait.
			Robot log: 'Second #updateServoPositions:'.
			self updateServoPositions: servos].
	(servos detect: [:each | each position isNil] ifNone: [nil]) notNil
		ifTrue: [
			| bad |
			bad := (servos select: [:each | each position isNil]) collect: [:each | each id].
			self error: 'servo position update failed for servo ids: ', bad printString].
	Robot log: 'Transitioning to a new pose: ', newPositions printString.
	currentPositions := (servos collect: [:each | each position]) asArray.
	Robot log: 'Start positions: ', currentPositions printString.

	deltas := (1 to: servos size) collect: [:each | (newPositions at: each) - (currentPositions at: each)].
	sliceFactors := self calculateSliceFactorsFor: numberOfCycles.
	cycleTime := totalMilliseconds // numberOfCycles.
	1 to: numberOfCycles do: [:eachCycle |
		| runTime |
		runTime := Time millisecondsToRun: [
			servos withIndexDo: [:eachServo :eachIndex |
				| newPosition |
				newPosition := (currentPositions at: eachIndex) + ((deltas at: eachIndex) * (sliceFactors at: eachCycle)).
				currentPositions at: eachIndex put: newPosition.
				eachServo desiredPosition: newPosition rounded].
			"Transcript cr; show: (servos collect: [:each | each desiredPosition]) printString."
			self syncWritePosition: servos].
		cycleTime > runTime
			ifTrue: [(Delay forMilliseconds: (cycleTime - runTime)) wait]]! !

!BioloidInterface methodsFor: 'special behavior' stamp: 'Jon 10/19/2023 18:06'!
updateServoPositions: servos

	servos do: [:each |
		each updatePositionUsing: self.
		(Delay forMilliseconds: 2) wait].
! !

!BioloidInterface methodsFor: 'bus i/o' stamp: 'Jon 10/23/2023 16:32'!
writeData: deviceId at: controlTableAddress data: writeBytes

	| length checksum buffer |
	length := writeBytes size + 3.
	checksum := deviceId + controlTableAddress + length + self class axWriteData.
	buffer := WriteStream on: (ByteArray new: 20).
	buffer 
		nextPut: 255;
		nextPut: 255;
		nextPut: deviceId;
		nextPut: length;
		nextPut: self class axWriteData;
		nextPut: controlTableAddress;
		nextPutAll: writeBytes.
	writeBytes do: [:each | checksum := checksum + each].
	buffer nextPut: 255 - (checksum \\ 256).
	serialPort nextPutAll: buffer contents.
	^self readStatusPacket! !

!BioloidInterface methodsFor: 'bus i/o' stamp: 'Jon 10/8/2023 14:09'!
writeOneByteRegister: deviceId at: controlTableAddress data: writeValue

	^self writeData: deviceId at: controlTableAddress data: (ByteArray with: writeValue)! !

!BioloidInterface methodsFor: 'bus i/o' stamp: 'Jon 10/8/2023 14:12'!
writeTwoByteRegister: deviceId at: controlTableAddress data: writeValue

	^self 
		writeData: deviceId 
		at: controlTableAddress 
		data: ((ByteArray new: 2) uint16At: 1 put: writeValue; yourself)! !

Object subclass: #Bus
	instanceVariableNames: 'serialPort'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Bus'!

!Bus methodsFor: 'private' stamp: 'Jon 4/22/2023 12:37'!
fillAndWritePacket: deviceId command: command data: dataBytes

	| packetLength bytes |
	packetLength := 6.
	dataBytes notNil
		ifTrue: [packetLength := packetLength + dataBytes size].
	bytes := ByteArray new: packetLength.
	bytes 
		at: 1 put: 16rFF;
		at: 2 put: 16rFF;
		at: 3 put: deviceId;
		at: 4 put: 2;
		at: 5 put: command.
	dataBytes notNil
		ifTrue: [
			bytes at: 4 put: 2 + dataBytes size.
			bytes replaceFrom: 6 to: 6 + dataBytes size - 1 with: dataBytes].
	bytes at: bytes size put: (((bytes copyFrom: 3 to: bytes size - 1) sum bitAnd: 255) bitXor: 255).
	serialPort nextPutAll: bytes! !

!Bus methodsFor: 'commands' stamp: 'Jon 10/8/2023 09:18'!
ping: deviceId
	"Send a PING request to a device.
	Returns true if the device responds to the ping, false if there is a bus timeout.
	A BusError exception will be raised if there are any other failures."

	| ping |
	self sendPing: deviceId.
	(Delay forMilliseconds: 10) wait.
	ping := true.
	[self readStatusPacket]
		on: BusError
		do: [:ex |
			ex isTimeout
				ifTrue: [ping := false]
				ifFalse: [ex pass]].
	^ping! !

Object subclass: #BusResult
	instanceVariableNames: 'value error'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Bus'!

!BusResult class methodsFor: 'instance creation' stamp: 'Jon 10/16/2023 19:16'!
error: errorCode

	^self new
		error: errorCode;
		yourself! !

!BusResult class methodsFor: 'instance creation' stamp: 'Jon 10/16/2023 19:17'!
on: result

	^self new
		value: result;
		yourself! !

!BusResult methodsFor: 'accessing' stamp: 'Jon 10/16/2023 19:17'!
error

	^error! !

!BusResult methodsFor: 'accessing' stamp: 'Jon 10/16/2023 19:17'!
error: anInteger

	error := anInteger! !

!BusResult methodsFor: 'testing' stamp: 'Jon 10/16/2023 19:20'!
isError

	^error notNil! !

!BusResult methodsFor: 'printing' stamp: 'Jon 10/16/2023 19:21'!
printOn: aStream

	aStream
		nextPutAll: self class name;
		nextPutAll: ' ('.
	self isError
		ifTrue: [aStream nextPutAll: 'ERROR: ', self error printString]
		ifFalse: [aStream nextPutAll: self value printString].
	aStream nextPut: $)! !

!BusResult methodsFor: 'accessing' stamp: 'Jon 10/16/2023 19:17'!
value

	^value! !

!BusResult methodsFor: 'accessing' stamp: 'Jon 10/16/2023 19:17'!
value: anObject

	value := anObject! !

Object subclass: #Chudnovsky
	instanceVariableNames: ''
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Support'!

!Chudnovsky methodsFor: 'accessing' stamp: 'Jon 11/18/2023 21:19'!
binarySplit: a with: b

	| pAB qAB rAB |

	b = (a + 1)
		ifTrue: [
			pAB := (6 * a - 5) negated * (2*a - 1)* (6*a - 1).
			qAB := 10939058860032000 * (a * a * a).
			rAB := pAB * (545140134 * a + 13591409)]
		ifFalse: [
			| m splitAM splitMB |
			m := (a + b) // 2.
			splitAM := self binarySplit: a with: m.
			splitMB := self binarySplit: m with: b.
			pAB := (splitAM at: 1) * (splitMB at: 1).
			qAB := (splitAM at: 2) * (splitMB at: 2).
			rAB := (splitMB at: 2) * (splitAM at: 3) + ((splitAM at: 1) * (splitMB at: 3))].
	
	^Array with: pAB with: qAB with: rAB! !

!Chudnovsky methodsFor: 'accessing' stamp: 'Jon 11/18/2023 21:19'!
chudnovsky: n digits: digits

	| split |
	
	split := self binarySplit: 1 with: n.
	^426880 * (split at: 2) * (self intSqrt: 10005 * (10 raisedToInteger: digits * 2)) // (13591409 * (split at: 2) + (split at: 3))! !

!Chudnovsky methodsFor: 'accessing' stamp: 'Jon 11/18/2023 21:19'!
intSqrt: n

	^n sqrtFloor! !

!Chudnovsky methodsFor: 'accessing' stamp: 'Jon 11/18/2023 21:20'!
piToDigits: n

	^self chudnovsky: n // 14 + 1 digits: n! !

Object subclass: #FSMState
	instanceVariableNames: 'name shortName model enterSelector updateSelector exitSelector startTime'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Navigation'!

!FSMState methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:13'!
elapsedTime

	^Time millisecondsSince: startTime! !

!FSMState methodsFor: 'execution' stamp: 'Jon 10/29/2023 13:12'!
enter

	startTime := Time millisecondClockValue.
	enterSelector notNil
		ifTrue: [model perform: enterSelector]! !

!FSMState methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:10'!
enterSelector

	^ enterSelector! !

!FSMState methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:10'!
enterSelector: aSymbol

	enterSelector := aSymbol! !

!FSMState methodsFor: 'execution' stamp: 'Jon 10/29/2023 13:12'!
exit

	exitSelector notNil
		ifTrue: [model perform: exitSelector]! !

!FSMState methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:10'!
exitSelector

	^ exitSelector! !

!FSMState methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:10'!
exitSelector: aSymbol

	exitSelector := aSymbol! !

!FSMState methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:10'!
model

	^ model! !

!FSMState methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:11'!
model: anObject

	model := anObject! !

!FSMState methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:11'!
name

	^name! !

!FSMState methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:11'!
name: aString

	name := aString! !

!FSMState methodsFor: 'printing' stamp: 'Jon 10/29/2023 14:17'!
printOn: aStream

	aStream
		nextPutAll: self class name;
		nextPutAll: ' (';
		nextPutAll: self name;
		nextPutAll: ')'! !

!FSMState methodsFor: 'accessing' stamp: 'Jon 4/26/2024 14:18'!
shortName

	^shortName! !

!FSMState methodsFor: 'accessing' stamp: 'Jon 4/26/2024 14:18'!
shortName: aString

	shortName := aString! !

!FSMState methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:10'!
startTime

	^ startTime! !

!FSMState methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:11'!
startTime: anInteger

	startTime := anInteger! !

!FSMState methodsFor: 'accessing' stamp: 'Jon 4/26/2024 14:19'!
telemetryDescription

	^self shortName! !

!FSMState methodsFor: 'execution' stamp: 'Jon 10/29/2023 13:12'!
update

	updateSelector notNil
		ifTrue: [model perform: updateSelector]! !

!FSMState methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:10'!
updateSelector

	^ updateSelector! !

!FSMState methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:10'!
updateSelector: aSymbol

	updateSelector := aSymbol! !

Object subclass: #FiniteStateMachine
	instanceVariableNames: 'robot name logChanges startState currentState nextState needToTriggerEnter cycleCount'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Navigation'!

!FiniteStateMachine class methodsFor: 'instance creation' stamp: 'Jon 10/29/2023 14:21'!
on: startState

	^self new
		startState: startState;
		yourself
		! !

!FiniteStateMachine methodsFor: 'accessing' stamp: 'Jon 5/22/2024 20:57'!
currentState

	^ currentState isNil
		ifTrue: [self startState]
		ifFalse: [currentState]! !

!FiniteStateMachine methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:14'!
currentState: anFSMState

	currentState := anFSMState! !

!FiniteStateMachine methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:14'!
cycleCount

	^ cycleCount! !

!FiniteStateMachine methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:14'!
cycleCount: anInteger

	cycleCount := anInteger! !

!FiniteStateMachine methodsFor: 'initializing' stamp: 'Jon 11/26/2023 19:12'!
initialize

	needToTriggerEnter := true.
	cycleCount := 0.
	logChanges := true.
! !

!FiniteStateMachine methodsFor: 'logging' stamp: 'Jon 11/27/2023 17:36'!
log: aString

	logChanges
		ifTrue: [Robot log: self name, ' - ', aString for: 'FSM']! !

!FiniteStateMachine methodsFor: 'accessing' stamp: 'Jon 11/26/2023 19:12'!
logChanges

	^logChanges! !

!FiniteStateMachine methodsFor: 'accessing' stamp: 'Jon 11/26/2023 19:12'!
logChanges: aBoolean

	logChanges := aBoolean! !

!FiniteStateMachine methodsFor: 'accessing' stamp: 'Jon 11/26/2023 17:36'!
name

	^name! !

!FiniteStateMachine methodsFor: 'accessing' stamp: 'Jon 11/26/2023 17:36'!
name: aString

	name := aString! !

!FiniteStateMachine methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:14'!
needToTriggerEnter

	^ needToTriggerEnter! !

!FiniteStateMachine methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:14'!
needToTriggerEnter: aBoolean

	needToTriggerEnter := aBoolean! !

!FiniteStateMachine methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:14'!
nextState

	^ nextState! !

!FiniteStateMachine methodsFor: 'accessing' stamp: 'Jon 10/29/2023 13:14'!
nextState: anFSMState

	nextState := anFSMState! !

!FiniteStateMachine methodsFor: 'accessing' stamp: 'Jon 10/29/2023 14:35'!
robot

	^ robot! !

!FiniteStateMachine methodsFor: 'accessing' stamp: 'Jon 10/29/2023 14:35'!
robot: aRobot

	robot := aRobot! !

!FiniteStateMachine methodsFor: 'accessing' stamp: 'Jon 10/29/2023 14:21'!
startState

	^startState! !

!FiniteStateMachine methodsFor: 'accessing' stamp: 'Jon 11/26/2023 18:06'!
startState: anFSMState

	startState := anFSMState! !

!FiniteStateMachine methodsFor: 'execution' stamp: 'Jon 11/27/2023 17:22'!
transitionTo: newState

	nextState := newState.
	self log: 'Transitioning from ', currentState name, ' to ', nextState name! !

!FiniteStateMachine methodsFor: 'execution' stamp: 'Jon 11/27/2023 17:29'!
update

	currentState isNil
		ifTrue: [
			self log: 'Setting currentState to startState: ', startState name.
			currentState := startState.
			nextState := currentState].

	needToTriggerEnter
		ifTrue: [
			self log: 'Entering ', currentState name.
			currentState enter.
			needToTriggerEnter := false].

	currentState == nextState
		ifFalse: [
			self log: 'Exiting ', currentState name.
			currentState exit.
			currentState := nextState.
			self log: 'Entering ', currentState name.
			currentState enter.
			cycleCount := 0].

	cycleCount := cycleCount + 1.
	"self log: 'Executing ', currentState name."
	currentState update! !

Object subclass: #Gait
	instanceVariableNames: 'name generators stepCount step pushStepCount liftHeight robot'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Support'!

!Gait class methodsFor: 'instance creation' stamp: 'Jon 10/21/2023 17:48'!
on: aRobot named: aString

	^self new
		robot: aRobot;
		name: aString;
		yourself! !

!Gait methodsFor: 'stepping' stamp: 'Jon 10/21/2023 17:46'!
doStep

	self step: (self step + 1) \\ self stepCount! !

!Gait methodsFor: 'stepping' stamp: 'Jon 10/21/2023 17:47'!
doStepBack

	self step: (self step - 1) \\ self stepCount! !

!Gait methodsFor: 'accessing' stamp: 'Jon 12/26/2023 11:44'!
generateSteps

	robot legNames do: [:each |
		generators at: each put: (GaitGenerator named: each for: self)]! !

!Gait methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:46'!
generatorNamed: aString

	^generators at: aString! !

!Gait methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:35'!
generators

	^ generators! !

!Gait methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:35'!
generators: aDictionary

	generators := aDictionary! !

!Gait methodsFor: 'initializing' stamp: 'Jon 10/21/2023 17:35'!
initialize

	generators := Dictionary new.
	step := 0.
! !

!Gait methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:35'!
liftHeight

	^ liftHeight! !

!Gait methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:35'!
liftHeight: aNumber

	liftHeight := aNumber! !

!Gait methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:35'!
name

	^name! !

!Gait methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:35'!
name: aString

	name := aString! !

!Gait methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:35'!
pushStepCount

	^ pushStepCount! !

!Gait methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:36'!
pushStepCount: anInteger

	pushStepCount := anInteger! !

!Gait methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:48'!
robot

	^robot! !

!Gait methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:49'!
robot: aRobot

	robot := aRobot! !

!Gait methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:35'!
step

	^ step! !

!Gait methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:36'!
step: anInteger

	step := anInteger! !

!Gait methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:35'!
stepCount

	^ stepCount! !

!Gait methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:36'!
stepCount: anInteger

	stepCount := anInteger! !

Object subclass: #GaitGenerator
	instanceVariableNames: 'name gait firstStep endPosition stepIndex generatedSteps'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Support'!

!GaitGenerator class methodsFor: 'utility' stamp: 'Jon 10/21/2023 18:15'!
generateStepPositionsForLength: length height: height stepCount: count

	| halfLength circumference points nextPoint halfStepCount run reverse stepLength x y |
	halfLength := length / 2.
	circumference := 0.0.
	(0.0 to: Float pi / 2.0 by: 0.01) do: [:each |
		circumference := circumference + ((halfLength * each sin) squared + (height * each cos) squared) sqrt].
	points := OrderedCollection new.
	nextPoint := 0.
	halfStepCount := count / 2.
	run := 0.0.
	(0.0 to: Float pi / 2.0 by: 0.01) do: [:each |
		(halfStepCount * run / circumference) >= nextPoint
			ifTrue: [
				x := halfLength negated * each cos.
				y := height * each sin.
				points add: (x roundTo: 0.01) @ (y roundTo: 0.01).
				nextPoint := nextPoint + 1].
		run := run + ((halfLength * each sin) squared + (height * each cos) squared) sqrt].
	reverse := points reversed collect: [:each | each x negated @ each y].
	points addAll: reverse.
	stepLength := length / count.
	x := points last x.
	count timesRepeat: [
		x := x - stepLength.
		points add: (x roundTo: 0.01) @ 0].
	^points! !

!GaitGenerator class methodsFor: 'instance creation' stamp: 'Jon 10/23/2023 17:50'!
named: aString for: aGait

	^self new
		name: aString;
		gait: aGait;
		generateSteps;
		endPosition: Point3D zero;
		yourself! !

!GaitGenerator methodsFor: 'stepping' stamp: 'Jon 10/29/2023 12:48'!
doStep

	stepIndex := (gait step + firstStep) \\ gait stepCount.
	self robot isMoving
		ifTrue: [
			| step |
			step := self generatedSteps at: stepIndex + 1.
			endPosition
				x: step x * self robot forwardSpeed / 2;
				y: step x * self robot sideSpeed / 2;
				z: step y * gait liftHeight negated;
				r: step x * self robot rotationSpeed / 2]
		ifFalse: [endPosition x: 0; y: 0; z: 0; r: 0]! !

!GaitGenerator methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:40'!
endPosition

	^ endPosition! !

!GaitGenerator methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:41'!
endPosition: aPoint3D

	endPosition := aPoint3D! !

!GaitGenerator methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:40'!
firstStep

	^ firstStep! !

!GaitGenerator methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:41'!
firstStep: anInteger

	firstStep := anInteger! !

!GaitGenerator methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:40'!
gait

	^ gait! !

!GaitGenerator methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:41'!
gait: aGait

	gait := aGait! !

!GaitGenerator methodsFor: 'private' stamp: 'Jon 10/21/2023 17:44'!
generateSteps

	generatedSteps := self class
		generateStepPositionsForLength: 2.0 
		height: 1.0 
		stepCount: gait stepCount // 2! !

!GaitGenerator methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:43'!
generatedSteps

	^generatedSteps! !

!GaitGenerator methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:43'!
generatedSteps: aCollection

	generatedSteps := aCollection! !

!GaitGenerator methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:41'!
name

	^name! !

!GaitGenerator methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:41'!
name: aString

	name := aString! !

!GaitGenerator methodsFor: 'accessing' stamp: 'Jon 10/23/2023 17:47'!
robot

	^gait robot! !

!GaitGenerator methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:40'!
stepIndex

	^ stepIndex! !

!GaitGenerator methodsFor: 'accessing' stamp: 'Jon 10/21/2023 17:41'!
stepIndex: anInteger

	stepIndex := anInteger! !

Object subclass: #IKSolution
	instanceVariableNames: 'joints'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Support'!

!IKSolution methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:24'!
ankle

	^joints at: #ankle ifAbsent: [nil]! !

!IKSolution methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:24'!
ankle: anInteger

	joints at: #ankle put: anInteger! !

!IKSolution methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:22'!
coxa

	^joints at: #coxa ifAbsent: [nil]! !

!IKSolution methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:23'!
coxa: anInteger

	joints at: #coxa put: anInteger! !

!IKSolution methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:23'!
femur

	^joints at: #femur ifAbsent: [nil]! !

!IKSolution methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:23'!
femur: anInteger

	joints at: #femur put: anInteger! !

!IKSolution methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:24'!
hip

	^joints at: #hip ifAbsent: [nil]! !

!IKSolution methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:23'!
hip: anInteger

	joints at: #hip put: anInteger! !

!IKSolution methodsFor: 'accessing' stamp: 'Jon 12/27/2023 20:08'!
hipRoll

	^joints at: #hipRoll ifAbsent: [nil]! !

!IKSolution methodsFor: 'accessing' stamp: 'Jon 12/27/2023 20:08'!
hipRoll: anInteger

	joints at: #hipRoll put: anInteger! !

!IKSolution methodsFor: 'accessing' stamp: 'Jon 12/27/2023 20:08'!
hipYaw

	^joints at: #hipYaw ifAbsent: [nil]! !

!IKSolution methodsFor: 'accessing' stamp: 'Jon 12/27/2023 20:08'!
hipYaw: anInteger

	joints at: #hipYaw put: anInteger! !

!IKSolution methodsFor: 'initializing' stamp: 'Jon 12/26/2023 10:22'!
initialize

	joints := Dictionary new.! !

!IKSolution methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:24'!
knee

	^joints at: #knee ifAbsent: [nil]! !

!IKSolution methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:24'!
knee: anInteger

	joints at: #knee put: anInteger! !

!IKSolution methodsFor: 'printing' stamp: 'Jon 12/26/2023 10:27'!
printOn: aStream

	aStream
		print: self class;
		nextPutAll: '('.
	joints keys
		do: [:eachKey |
			aStream
				nextPutAll: eachKey;
				nextPutAll: '=';
				print: (joints at: eachKey)]
		separatedBy: [aStream nextPutAll: ', '].
	aStream nextPutAll: ')'! !

!IKSolution methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:23'!
tibia

	^joints at: #tibia ifAbsent: [nil]! !

!IKSolution methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:23'!
tibia: anInteger

	joints at: #tibia put: anInteger! !

Object subclass: #LocationManager
	instanceVariableNames: 'position robot lastUpdateTime'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Sensors'!

!LocationManager class methodsFor: 'instance creation' stamp: 'Jon 5/14/2024 14:02'!
on: aRobot

	^self new
		robot: aRobot;
		yourself! !

!LocationManager methodsFor: 'initialization' stamp: 'Jon 5/14/2024 14:13'!
initialize

	position := 0@0.
	lastUpdateTime := nil.! !

!LocationManager methodsFor: 'accessing' stamp: 'Jon 5/14/2024 14:13'!
lastUpdateTime

	^lastUpdateTime! !

!LocationManager methodsFor: 'accessing' stamp: 'Jon 5/14/2024 14:13'!
lastUpdateTime: aNumber

	lastUpdateTime := aNumber! !

!LocationManager methodsFor: 'accessing' stamp: 'Jon 5/14/2024 14:01'!
position

	^position! !

!LocationManager methodsFor: 'accessing' stamp: 'Jon 5/14/2024 14:01'!
position: aPoint

	position := aPoint! !

!LocationManager methodsFor: 'printing' stamp: 'Jon 5/14/2024 18:35'!
printOn: aStream

	aStream
		nextPutAll: self class name;
		nextPutAll: '('.
	self position x printOn: aStream maxDecimalPlaces: 2.
	aStream nextPutAll: ', '.
	self position y printOn: aStream maxDecimalPlaces: 2.
	aStream nextPutAll: ')'.! !

!LocationManager methodsFor: 'accessing' stamp: 'Jon 5/14/2024 14:01'!
robot

	^robot! !

!LocationManager methodsFor: 'accessing' stamp: 'Jon 5/14/2024 14:01'!
robot: aRobot

	robot := aRobot! !

!LocationManager methodsFor: 'updating' stamp: 'Jon 5/18/2024 11:58'!
update

	| distancePerCycle distancePerSecond current delta distanceCovered |
	robot directHeading isNil
		ifTrue: [^self].
	lastUpdateTime isNil
		ifTrue: [
			lastUpdateTime := Time millisecondClockValue.
			^self]
		ifFalse: [
			current := Time millisecondClockValue.
			delta := current - lastUpdateTime.
			lastUpdateTime := current].
	distancePerCycle := robot motion forwardSpeed.
	distancePerSecond := distancePerCycle * 2.  "2 gait cycles per second"
	distanceCovered := delta / 1000.0 * distancePerSecond.
	self updatePositionFrom: distanceCovered! !

!LocationManager methodsFor: 'updating' stamp: 'Jon 5/14/2024 14:19'!
updatePositionFrom: distanceCovered
	"Update the position, using distanceCovered and the robot's current heading."

	| deltaPosition heading |
	heading := robot directHeading.
	deltaPosition := Point r: distanceCovered degrees: heading.
	self position: self position + deltaPosition! !

Object subclass: #Metro
	instanceVariableNames: 'interval previous'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Support'!

!Metro class methodsFor: 'instance creation' stamp: 'Jon 4/22/2023 11:52'!
on: intervalMilliseconds

	^self new
		interval: intervalMilliseconds;
		yourself! !

!Metro methodsFor: 'updating' stamp: 'Jon 4/22/2023 11:55'!
check

	(Time millisecondsSince: previous) >= interval
		ifTrue: [
			previous := Time millisecondClockValue.
			^true].
	^false! !

!Metro methodsFor: 'initializing' stamp: 'Jon 4/22/2023 11:53'!
initialize

	previous := Time millisecondClockValue! !

!Metro methodsFor: 'accessing' stamp: 'Jon 4/22/2023 11:53'!
interval: anInteger

	interval := anInteger! !

Object subclass: #Motion
	instanceVariableNames: 'forwardSpeed sideSpeed rotationSpeed'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Support'!

!Motion methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:12'!
forwardSpeed

	^ forwardSpeed! !

!Motion methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:12'!
forwardSpeed: aNumber

	forwardSpeed := aNumber! !

!Motion methodsFor: 'testing' stamp: 'Jon 10/21/2023 17:56'!
isMoving

	^(forwardSpeed abs > 5) or: [(sideSpeed abs > 5) or: [rotationSpeed abs > 0.05]]! !

!Motion methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:12'!
rotationSpeed

	^ rotationSpeed! !

!Motion methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:13'!
rotationSpeed: aNumber

	rotationSpeed := aNumber! !

!Motion methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:12'!
sideSpeed

	^ sideSpeed! !

!Motion methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:13'!
sideSpeed: aNumber

	sideSpeed := aNumber! !

Object subclass: #Navigator
	instanceVariableNames: 'robot triggered outputSpeed outputRotationRate'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Navigation'!

Navigator subclass: #CloseObstacleNavigator
	instanceVariableNames: ''
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Navigation'!

Navigator subclass: #FailsafeNavigator
	instanceVariableNames: ''
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Navigation'!

Navigator subclass: #MissionNavigator
	instanceVariableNames: ''
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Navigation'!

Navigator subclass: #ObstacleNavigator
	instanceVariableNames: ''
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Navigation'!

Object subclass: #OldNavigator
	instanceVariableNames: 'robot finished'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Navigation'!

OldNavigator subclass: #FiniteStateMachineNavigator
	instanceVariableNames: 'stateMachine'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Navigation'!

!FiniteStateMachineNavigator methodsFor: 'accessing' stamp: 'Jon 10/29/2023 14:19'!
stateMachine

	^ stateMachine! !

!FiniteStateMachineNavigator methodsFor: 'accessing' stamp: 'Jon 10/29/2023 14:19'!
stateMachine: aFiniteStateMachine

	stateMachine := aFiniteStateMachine! !

!FiniteStateMachineNavigator methodsFor: 'accessing' stamp: 'Jon 5/24/2024 19:08'!
targetLocation

	^0 @ 0 ! !

!FiniteStateMachineNavigator methodsFor: 'accessing' stamp: 'Jon 5/24/2024 19:08'!
targetName

	^'None'! !

!FiniteStateMachineNavigator methodsFor: 'accessing' stamp: 'Jon 4/26/2024 14:18'!
telemetryDescription

	^stateMachine currentState telemetryDescription! !

!FiniteStateMachineNavigator methodsFor: 'updating' stamp: 'Jon 10/29/2023 19:20'!
update

	stateMachine update! !

FiniteStateMachineNavigator subclass: #LidarScanNavigator
	instanceVariableNames: 'prepareForScanState scanState recoverState forwardOffset goalOffset headCurrent headFinish scanSensors rangeMap poser transitionToStandState'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Navigation'!

!LidarScanNavigator methodsFor: 'state handling' stamp: 'Jon 12/10/2023 18:45'!
enterPrepareForScanState
	"Stop walking, get set to rotate head and push head forwards."

	forwardOffset := 0.
	goalOffset := -75.
	headCurrent := 511.
	headFinish := headCurrent - self halfHeadYawOffset.
	robot runIK: true.! !

!LidarScanNavigator methodsFor: 'state handling' stamp: 'Jon 12/10/2023 18:51'!
enterTransitionToStandState
	"Stop walking, get set to rotate head and push head forwards."

	robot
		forwardSpeed: 0;
		rotationSpeed: 0.

	poser := PoseTransition on: robot to: Robot standingPose over: 25.
! !

!LidarScanNavigator methodsFor: 'private' stamp: 'Jon 12/10/2023 13:31'!
halfHeadYawOffset
	"45 degrees to servo position. 1024 values spread over 300 degrees = ~153."

	^153! !

!LidarScanNavigator methodsFor: 'state handling' stamp: 'Jon 12/10/2023 18:46'!
handlePrepareForScanState

	forwardOffset := forwardOffset - 3.
	headCurrent := (headCurrent - 7) max: headFinish.
	robot orientation forwardOffset: forwardOffset.
	(robot head jointNamed: 'Head Yaw') servo desiredPosition: headCurrent.
	robot syncServos: robot servos.

	forwardOffset <= goalOffset
		ifTrue: [
			robot runIK: false.
			self finished: true.
			"stateMachine transitionTo: scanState"].! !

!LidarScanNavigator methodsFor: 'state handling' stamp: 'Jon 12/10/2023 18:24'!
handleTransitionToStandState

	poser finished
		ifTrue: [stateMachine transitionTo: prepareForScanState].

	poser execute! !

!LidarScanNavigator methodsFor: 'initializing' stamp: 'Jon 12/10/2023 18:50'!
initialize

	super initialize.

	transitionToStandState := self newTransitionToStandState.
	prepareForScanState := self newPrepareForScanState.
	"scanState := self newScanState.
	recoverState := self newRecoverState."
	stateMachine := (FiniteStateMachine on: transitionToStandState) 
		name: 'lidarScan';
		robot: robot;
		yourself.! !

!LidarScanNavigator methodsFor: 'accessing' stamp: 'Jon 5/22/2024 21:01'!
name

	^'Lidar Scan Navigator'! !

!LidarScanNavigator methodsFor: 'state creation' stamp: 'Jon 4/26/2024 14:20'!
newPrepareForScanState

	^FSMState new
		name: 'Prepare for Scan';
		shortName: 'ScanPrep';
		model: self;
		enterSelector: #enterPrepareForScanState;
		updateSelector: #handlePrepareForScanState;
		yourself! !

!LidarScanNavigator methodsFor: 'state creation' stamp: 'Jon 4/26/2024 14:21'!
newRecoverState

	^FSMState new
		name: 'Recover';
		shortName: 'Recover';
		model: self;
		updateSelector: #handleRecoverState;
		yourself! !

!LidarScanNavigator methodsFor: 'state creation' stamp: 'Jon 4/26/2024 14:21'!
newScanState

	^FSMState new
		name: 'Scan';
		shortName: 'Scan';
		model: self;
		enterSelector: #enterScanState;
		updateSelector: #handleScanState;
		yourself! !

!LidarScanNavigator methodsFor: 'state creation' stamp: 'Jon 4/26/2024 14:21'!
newTransitionToStandState

	^FSMState new
		name: 'Transition to Stand';
		shortName: 'Transition';
		model: self;
		enterSelector: #enterTransitionToStandState;
		updateSelector: #handleTransitionToStandState;
		yourself! !

!LidarScanNavigator methodsFor: 'testing' stamp: 'Jon 12/10/2023 17:15'!
usesIK

	^false! !

FiniteStateMachineNavigator subclass: #QuickTripNavigator
	instanceVariableNames: 'startHeading targetLocation targetName startZoneLocation endZoneLocation walkToEndZoneState reachedEndZoneState turnAroundState walkToStartZoneState finishedState startState'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Navigation'!

!QuickTripNavigator methodsFor: 'state handling' stamp: 'Jon 5/24/2024 19:09'!
enterFinishedState

	robot 
		forwardSpeed: 0;
		rotationSpeed: 0.
	targetName := 'None'.! !

!QuickTripNavigator methodsFor: 'state handling' stamp: 'Jon 5/14/2024 19:25'!
enterReachedEndZoneState

	robot forwardSpeed: Robot startForwardSpeed.
! !

!QuickTripNavigator methodsFor: 'state handling' stamp: 'Jon 5/14/2024 21:07'!
enterStartState

	robot 
		forwardSpeed: 0;
		rotationSpeed: 0.
! !

!QuickTripNavigator methodsFor: 'state handling' stamp: 'Jon 5/14/2024 19:27'!
enterTurnAroundState

	robot 
		forwardSpeed: 0;
		rotationSpeed: 0.75.

! !

!QuickTripNavigator methodsFor: 'state handling' stamp: 'Jon 5/29/2024 19:14'!
enterWalkToEndZoneState

	robot forwardSpeed: Robot startForwardSpeed.
	startHeading := robot heading.
	startZoneLocation := 0 @ 0.
	endZoneLocation := Point r: 4630 degrees: startHeading.
	targetLocation := endZoneLocation.
	targetName := 'End Zone'.
	Robot
		log: 'Start Heading: ', startHeading printString for: 'QuickTrip';
		log: 'End Zone Location: ', (endZoneLocation x printShowingDecimalPlaces: 2), ' @ ',  (endZoneLocation y printShowingDecimalPlaces: 2) for: 'QuickTrip'.
! !

!QuickTripNavigator methodsFor: 'state handling' stamp: 'Jon 5/24/2024 19:09'!
enterWalkToStartZoneState

	robot forwardSpeed: Robot startForwardSpeed.
	targetLocation := startZoneLocation.
	targetName := 'Start Zone'.! !

!QuickTripNavigator methodsFor: 'state handling' stamp: 'Jon 5/14/2024 19:34'!
handleFinishedState

! !

!QuickTripNavigator methodsFor: 'state handling' stamp: 'Jon 5/14/2024 19:26'!
handleReachedEndZoneState

	reachedEndZoneState elapsedTime > 1000
		ifTrue: [stateMachine transitionTo: turnAroundState]! !

!QuickTripNavigator methodsFor: 'state handling' stamp: 'Jon 5/14/2024 21:16'!
handleStartState

	startState elapsedTime > 600
		ifTrue: [stateMachine transitionTo: walkToEndZoneState]! !

!QuickTripNavigator methodsFor: 'state handling' stamp: 'Jon 5/14/2024 19:47'!
handleTurnAroundState

	| desiredHeading deltaHeading |
	Robot log: 'Robot heading: ', robot directHeading printString for: turnAroundState name.
	desiredHeading := (robot location bearingToPoint: startZoneLocation) - 90 \\ 360.
	Robot log: '     desired heading: ', desiredHeading printString for: turnAroundState name.
	deltaHeading := (robot directHeading - desiredHeading) abs.
	Robot log: '     delta heading: ', deltaHeading printString for: turnAroundState name.
	deltaHeading < 90
		ifTrue: [
			robot rotationSpeed: 0.5.
			deltaHeading < 45
				ifTrue: [robot rotationSpeed: 0.25].
			deltaHeading < 10
				ifTrue: [robot rotationSpeed: 0.1].
			deltaHeading < 5
				ifTrue: [
					robot rotationSpeed: 0.
					stateMachine transitionTo: walkToStartZoneState]]
! !

!QuickTripNavigator methodsFor: 'state handling' stamp: 'Jon 5/20/2024 18:41'!
handleWalkToEndZoneState

	| desiredHeading deltaHeading distanceToGoal |
	robot isFullSpeedForward
		ifFalse: [robot incrementForwardSpeed: 2].

	desiredHeading := (robot location bearingToPoint: endZoneLocation) - 90 \\ 360.
	deltaHeading := robot heading - desiredHeading.
	deltaHeading abs < 2
		ifTrue: [robot rotationSpeed: 0]
		ifFalse: [
			| speed |
			speed := (deltaHeading / 180.0) * 0.75.
			speed > 0.75
				ifTrue: [speed := 0.75].
			speed < -0.75
				ifTrue: [speed := -0.75].
			robot rotationSpeed: speed].

	distanceToGoal := robot location dist: endZoneLocation.
	distanceToGoal < 100
		ifTrue: [stateMachine transitionTo: reachedEndZoneState].

	Robot
		log: 'heading: ', robot heading printString, ' delta heading: ', deltaHeading printString for: walkToEndZoneState name;
		log: 'distance to zone: ', distanceToGoal printString for: walkToEndZoneState name.! !

!QuickTripNavigator methodsFor: 'state handling' stamp: 'Jon 5/20/2024 18:41'!
handleWalkToStartZoneState

	| desiredHeading deltaHeading distanceToGoal |
	robot isFullSpeedForward
		ifFalse: [robot incrementForwardSpeed: 2].

	desiredHeading := (robot location bearingToPoint: startZoneLocation) - 90 \\ 360.
	deltaHeading := robot heading - desiredHeading.
	deltaHeading abs < 2
		ifTrue: [robot rotationSpeed: 0]
		ifFalse: [
			| speed |
			speed := (deltaHeading / 180.0) * 0.75.
			speed > 0.75
				ifTrue: [speed := 0.75].
			speed < -0.75
				ifTrue: [speed := -0.75].
			robot rotationSpeed: speed].

	distanceToGoal := robot location dist: startZoneLocation.
	distanceToGoal < 100
		ifTrue: [stateMachine transitionTo: finishedState].

	Robot
		log: 'heading: ', robot heading printString, ' delta heading: ', deltaHeading printString for: walkToStartZoneState name;
		log: 'distance to zone: ', distanceToGoal printString for: walkToStartZoneState name.! !

!QuickTripNavigator methodsFor: 'initializing' stamp: 'Jon 5/24/2024 19:08'!
initialize

	super initialize.

	startState := self newStartState.
	walkToEndZoneState := self newWalkToEndZoneState.
	reachedEndZoneState := self newReachedEndZoneState.
	turnAroundState := self newTurnAroundState.
	walkToStartZoneState := self newWalkToStartZoneState.
	finishedState := self newFinishedState.
	stateMachine := (FiniteStateMachine on: startState) 
		name: 'quick trip';
		robot: robot;
		yourself.

	targetLocation := 0 @ 0.
	targetName := 'None'.! !

!QuickTripNavigator methodsFor: 'accessing' stamp: 'Jon 5/22/2024 21:01'!
name

	^'Quick Trip Navigator'! !

!QuickTripNavigator methodsFor: 'state creation' stamp: 'Jon 5/14/2024 19:23'!
newFinishedState

	^FSMState new
		name: 'Finished';
		shortName: 'Finished';
		model: self;
		enterSelector: #enterFinishedState;
		updateSelector: #handleFinishedState;
		yourself! !

!QuickTripNavigator methodsFor: 'state creation' stamp: 'Jon 5/14/2024 19:21'!
newReachedEndZoneState

	^FSMState new
		name: 'Reached End Zone';
		shortName: '@EndZone';
		model: self;
		enterSelector: #enterReachedEndZoneState;
		updateSelector: #handleReachedEndZoneState;
		yourself! !

!QuickTripNavigator methodsFor: 'state creation' stamp: 'Jon 5/14/2024 21:14'!
newStartState

	^FSMState new
		name: 'Start';
		shortName: 'Start';
		model: self;
		enterSelector: #enterStartState;
		updateSelector: #handleStartState;
		yourself! !

!QuickTripNavigator methodsFor: 'state creation' stamp: 'Jon 5/14/2024 19:22'!
newTurnAroundState

	^FSMState new
		name: 'Turn Around';
		shortName: 'TurnAround';
		model: self;
		enterSelector: #enterTurnAroundState;
		updateSelector: #handleTurnAroundState;
		yourself! !

!QuickTripNavigator methodsFor: 'state creation' stamp: 'Jon 5/14/2024 19:21'!
newWalkToEndZoneState

	^FSMState new
		name: 'Walk To End Zone';
		shortName: 'W2EndZone';
		model: self;
		enterSelector: #enterWalkToEndZoneState;
		updateSelector: #handleWalkToEndZoneState;
		yourself! !

!QuickTripNavigator methodsFor: 'state creation' stamp: 'Jon 5/14/2024 19:22'!
newWalkToStartZoneState

	^FSMState new
		name: 'Walk To Start Zone';
		shortName: 'W2StartZone';
		model: self;
		enterSelector: #enterWalkToStartZoneState;
		updateSelector: #handleWalkToStartZoneState;
		yourself! !

!QuickTripNavigator methodsFor: 'accessing' stamp: 'Jon 5/24/2024 19:06'!
targetLocation

	^targetLocation

	! !

!QuickTripNavigator methodsFor: 'accessing' stamp: 'Jon 5/24/2024 20:08'!
targetName

	^targetName! !

FiniteStateMachineNavigator subclass: #RandomWalkNavigator
	instanceVariableNames: 'waitingForButtonState waitingForNoButtonState walkingState obstacleAvoidanceState shutdownState watchdogState watchdogWaitState watchdogStateMachine handlingSideObstacle watchdogServoId'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Navigation'!

!RandomWalkNavigator methodsFor: 'state handling' stamp: 'Jon 11/5/2023 13:50'!
enterObstacleAvoidanceState

	robot stop.

	"First case - obstacle on both sides."
	robot obstacleLeft & robot obstacleRight
		ifTrue: [^robot rotateAvoidObstacleRandom].

	"Next, obstacle only on left."
	robot obstacleLeft
		ifTrue: [^robot rotateAvoidObstacleRight].

	"Next, obstacle only on right."
	robot obstacleRight
		ifTrue: [^robot rotateAvoidObstacleLeft].

	"Clear both sides."
	robot rotateAvoidObstacleRandom! !

!RandomWalkNavigator methodsFor: 'state handling' stamp: 'Jon 11/5/2023 13:53'!
enterShutdownState

	robot stop.
	finished := true.
! !

!RandomWalkNavigator methodsFor: 'state handling' stamp: 'Jon 11/5/2023 13:39'!
enterWaitingForButtonState

	self robot stop! !

!RandomWalkNavigator methodsFor: 'state handling' stamp: 'Jon 11/5/2023 13:26'!
enterWalkingState

	robot 
		forwardSpeed: Robot startForwardSpeed;
		rotationSpeed: Robot forwardRotZ.
	handlingSideObstacle := false! !

!RandomWalkNavigator methodsFor: 'state handling' stamp: 'Jon 11/5/2023 13:53'!
handleObstacleAvoidanceState

	robot obstacleFront not & robot obstacleLeftFront not & robot obstacleRightFront not
		ifTrue: [stateMachine transitionTo: walkingState].

	robot buttonPressed
		ifTrue: [stateMachine transitionTo: shutdownState].
! !

!RandomWalkNavigator methodsFor: 'state handling' stamp: 'Jon 11/5/2023 13:16'!
handleWaitingForButtonState

	self robot buttonPressed
		ifTrue: [stateMachine transitionTo: waitingForNoButtonState]! !

!RandomWalkNavigator methodsFor: 'state handling' stamp: 'Jon 11/5/2023 13:16'!
handleWaitingForNoButtonState

	self robot buttonPressed
		ifFalse: [stateMachine transitionTo: walkingState]! !

!RandomWalkNavigator methodsFor: 'state handling' stamp: 'Jon 11/27/2023 17:24'!
handleWalkingState

	robot isFullSpeedForward
		ifFalse: [robot incrementForwardSpeed: 2].

	robot buttonPressed
		ifTrue: [stateMachine transitionTo: shutdownState].

	robot frontRange < Robot frontSensorObstacle
		ifTrue: [
			Robot log: 'Avoiding front obstacle' for: 'Navigator'.
			stateMachine transitionTo: obstacleAvoidanceState.
			handlingSideObstacle := false.
			^self].

	(robot rightRange < Robot sideSensorObstacle or: [robot frontRightRange < Robot sideSensorObstacle])
		ifTrue: [
			robot rotationSpeed: Robot sideObstacleTurnLeftSpeed.
			handlingSideObstacle
				ifFalse: [
					Robot log: 'Avoiding right side obstacle' for: 'Navigator'.
					handlingSideObstacle := true].
			^self].

	(robot leftRange < Robot sideSensorObstacle or: [robot frontLeftRange < Robot sideSensorObstacle])
		ifTrue: [
			robot rotationSpeed: Robot sideObstacleTurnRightSpeed.
			handlingSideObstacle
				ifFalse: [
					Robot log: 'Avoiding left side obstacle' for: 'Navigator'.
					handlingSideObstacle := true].
			^self].

	robot rotationSpeed: Robot forwardRotZ.
	handlingSideObstacle
		ifTrue: [
			Robot log: 'Done avoiding side obstacle' for: 'Navigator'.
			handlingSideObstacle := false].
! !

!RandomWalkNavigator methodsFor: 'state handling' stamp: 'Jon 11/27/2023 17:24'!
handleWatchdogState

	| result |
	(result := robot checkVoltageAndTemperature: watchdogServoId) notNil
		ifTrue: [
			Robot log: 'Shutting down due to ', result for: 'Watchdog'.
			^stateMachine transitionTo: shutdownState].

	watchdogServoId := watchdogServoId + 1.
	watchdogServoId > 12
		ifTrue: [watchdogServoId := 1].

	watchdogStateMachine transitionTo: watchdogWaitState! !

!RandomWalkNavigator methodsFor: 'state handling' stamp: 'Jon 11/5/2023 14:06'!
handleWatchdogWaitState

	watchdogStateMachine currentState elapsedTime > 2000
		ifTrue: [watchdogStateMachine transitionTo: watchdogState]! !

!RandomWalkNavigator methodsFor: 'initializing' stamp: 'Jon 4/25/2024 20:17'!
initialize

	super initialize.
	handlingSideObstacle := false.

	waitingForButtonState := self newWaitingForButtonState.
	waitingForNoButtonState := self newWaitingForNoButtonState.
	walkingState := self newWalkingState.
	obstacleAvoidanceState := self newObstacleAvoidanceState.
	shutdownState := self newShutdownState.
	stateMachine := (FiniteStateMachine on: walkingState) 
		name: 'navigation';
		robot: robot;
		yourself.

	watchdogState := self newWatchdogState.
	watchdogWaitState := self newWatchdogWaitState.
	watchdogStateMachine := (FiniteStateMachine on: watchdogState) 
		name: 'watchdog';
		robot: robot;
		logChanges: false;
		yourself.
	watchdogServoId := 1.
! !

!RandomWalkNavigator methodsFor: 'accessing' stamp: 'Jon 5/22/2024 21:01'!
name

	^'Random Walk Navigator'! !

!RandomWalkNavigator methodsFor: 'state creation' stamp: 'Jon 4/26/2024 14:19'!
newObstacleAvoidanceState

	^FSMState new
		name: 'Obstacle Avoidance';
		shortName: 'Obstacle';
		model: self;
		enterSelector: #enterObstacleAvoidanceState;
		updateSelector: #handleObstacleAvoidanceState;
		yourself! !

!RandomWalkNavigator methodsFor: 'state creation' stamp: 'Jon 4/26/2024 14:19'!
newShutdownState

	^FSMState new
		name: 'Shutdown';
		shortName: 'Shutdown';
		model: self;
		enterSelector: #enterShutdownState;
		yourself! !

!RandomWalkNavigator methodsFor: 'state creation' stamp: 'Jon 4/26/2024 14:19'!
newWaitingForButtonState

	^FSMState new
		name: 'Waiting for button';
		shortName: 'WaitButton';
		model: self;
		enterSelector: #enterWaitingForButtonState;
		updateSelector: #handleWaitingForButtonState;
		yourself! !

!RandomWalkNavigator methodsFor: 'state creation' stamp: 'Jon 4/26/2024 14:20'!
newWaitingForNoButtonState

	^FSMState new
		name: 'Waiting for no button';
		shortName: 'WaitNoButton';
		model: self;
		updateSelector: #handleWaitingForNoButtonState;
		yourself! !

!RandomWalkNavigator methodsFor: 'state creation' stamp: 'Jon 4/26/2024 14:20'!
newWalkingState

	^FSMState new
		name: 'Walking';
		shortName: 'Walking';
		model: self;
		enterSelector: #enterWalkingState;
		updateSelector: #handleWalkingState;
		yourself! !

!RandomWalkNavigator methodsFor: 'state creation' stamp: 'Jon 4/26/2024 14:20'!
newWatchdogState

	^FSMState new
		name: 'Watchdog';
		shortName: 'Watchdog';
		model: self;
		updateSelector: #handleWatchdogState;
		yourself! !

!RandomWalkNavigator methodsFor: 'state creation' stamp: 'Jon 4/26/2024 14:20'!
newWatchdogWaitState

	^FSMState new
		name: 'Watchdog Wait';
		shortName: 'WatchdogWait';
		model: self;
		updateSelector: #handleWatchdogWaitState;
		yourself! !

!RandomWalkNavigator methodsFor: 'updating' stamp: 'Jon 11/5/2023 13:13'!
update

	watchdogStateMachine update.
	super update! !

FiniteStateMachineNavigator subclass: #RozIMUCalibrationNavigator
	instanceVariableNames: 'startState calibratingState finishedState'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Navigation'!

!RozIMUCalibrationNavigator methodsFor: 'state handling' stamp: 'Jon 5/29/2024 19:38'!
enterCalibratingState

	robot sensorManager imu startCalibration! !

!RozIMUCalibrationNavigator methodsFor: 'state handling' stamp: 'Jon 5/29/2024 19:36'!
enterFinishedState! !

!RozIMUCalibrationNavigator methodsFor: 'state handling' stamp: 'Jon 5/29/2024 19:36'!
enterStartState

	robot 
		forwardSpeed: 0;
		rotationSpeed: 0.
! !

!RozIMUCalibrationNavigator methodsFor: 'state handling' stamp: 'Jon 5/29/2024 19:36'!
handleFinishedState

! !

!RozIMUCalibrationNavigator methodsFor: 'state handling' stamp: 'Jon 5/29/2024 19:36'!
handleStartState

	startState elapsedTime > 1000
		ifTrue: [stateMachine transitionTo: calibratingState]! !

!RozIMUCalibrationNavigator methodsFor: 'initializing' stamp: 'Jon 5/29/2024 19:34'!
initialize

	super initialize.

	startState := self newStartState.
	calibratingState := self newCalibratingState.
	finishedState := self newFinishedState.
	stateMachine := (FiniteStateMachine on: startState) 
		name: 'calibrate';
		robot: robot;
		yourself.
! !

!RozIMUCalibrationNavigator methodsFor: 'accessing' stamp: 'Jon 5/29/2024 19:33'!
name

	^'Roz IMU Calibration Navigator'! !

!RozIMUCalibrationNavigator methodsFor: 'state creation' stamp: 'Jon 5/29/2024 19:35'!
newCalibratingState

	^FSMState new
		name: 'Calibrating';
		shortName: 'Calibrating';
		model: self;
		enterSelector: #enterCalibratingState;
		updateSelector: #handleCalibratingState;
		yourself! !

!RozIMUCalibrationNavigator methodsFor: 'state creation' stamp: 'Jon 5/29/2024 19:35'!
newFinishState

	^FSMState new
		name: 'Finish';
		shortName: 'Finish';
		model: self;
		enterSelector: #enterFinishState;
		updateSelector: #handleFinishState;
		yourself! !

!RozIMUCalibrationNavigator methodsFor: 'state creation' stamp: 'Jon 5/29/2024 19:34'!
newStartState

	^FSMState new
		name: 'Start';
		shortName: 'Start';
		model: self;
		enterSelector: #enterStartState;
		updateSelector: #handleStartState;
		yourself! !

FiniteStateMachineNavigator subclass: #SimpleNavigator
	instanceVariableNames: 'walkingState'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Navigation'!

!SimpleNavigator methodsFor: 'state handling' stamp: 'Jon 5/14/2024 18:26'!
enterWalkingState

	robot 
		forwardSpeed: 0; "Robot startForwardSpeed;"
		rotationSpeed: 0.75! !

!SimpleNavigator methodsFor: 'state handling' stamp: 'Jon 5/14/2024 18:19'!
handleWalkingState

	robot forwardSpeed > 0
		ifTrue: [
			robot isFullSpeedForward
				ifFalse: [robot incrementForwardSpeed: 2]].! !

!SimpleNavigator methodsFor: 'initializing' stamp: 'Jon 12/26/2023 12:08'!
initialize

	super initialize.

	walkingState := self newWalkingState.
	stateMachine := (FiniteStateMachine on: walkingState) 
		name: 'navigation';
		robot: robot;
		yourself.
! !

!SimpleNavigator methodsFor: 'accessing' stamp: 'Jon 5/22/2024 21:02'!
name

	^'Simple Navigator'! !

!SimpleNavigator methodsFor: 'state creation' stamp: 'Jon 4/26/2024 14:21'!
newWalkingState

	^FSMState new
		name: 'Walking';
		shortName: 'Walking';
		model: self;
		enterSelector: #enterWalkingState;
		updateSelector: #handleWalkingState;
		yourself! !

FiniteStateMachineNavigator subclass: #StartupNavigator
	instanceVariableNames: 'waitingForButtonState waitingForNoButtonState finishState'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Navigation'!

!StartupNavigator methodsFor: 'state handling' stamp: 'Jon 10/29/2023 14:30'!
enterWaitingForButtonState

	self robot forwardSpeed: 0.
	self robot rotationSpeed: 0.0.! !

!StartupNavigator methodsFor: 'state handling' stamp: 'Jon 10/29/2023 14:33'!
handleFinishState

	finished := true! !

!StartupNavigator methodsFor: 'state handling' stamp: 'Jon 10/29/2023 14:32'!
handleWaitingForButtonState

	self robot buttonPressed
		ifTrue: [stateMachine transitionTo: waitingForNoButtonState]! !

!StartupNavigator methodsFor: 'state handling' stamp: 'Jon 10/29/2023 14:33'!
handleWaitingForNoButtonState

	self robot buttonPressed
		ifFalse: [stateMachine transitionTo: finishState]! !

!StartupNavigator methodsFor: 'initializing' stamp: 'Jon 10/29/2023 14:35'!
initialize

	super initialize.
	waitingForButtonState := self newWaitingForButtonState.
	waitingForNoButtonState := self newWaitingForNoButtonState.
	finishState := self newFinishState.
	stateMachine := (FiniteStateMachine on: finishState) 
		robot: robot;
		yourself! !

!StartupNavigator methodsFor: 'accessing' stamp: 'Jon 5/22/2024 21:02'!
name

	^'Startup Navigator'! !

!StartupNavigator methodsFor: 'state creation' stamp: 'Jon 4/26/2024 14:21'!
newFinishState

	^FSMState new
		name: 'Finish';
		shortName: 'Finish';
		model: self;
		enterSelector: #enterFinishState;
		yourself! !

!StartupNavigator methodsFor: 'state creation' stamp: 'Jon 4/26/2024 14:21'!
newWaitingForButtonState

	^FSMState new
		name: 'Waiting for button';
		shortName: 'WaitButton';
		model: self;
		enterSelector: #enterWaitingForButtonState;
		updateSelector: #handleWaitingForButtonState;
		yourself! !

!StartupNavigator methodsFor: 'state creation' stamp: 'Jon 4/26/2024 14:21'!
newWaitingForNoButtonState

	^FSMState new
		name: 'Waiting for no button';
		shortName: 'WaitNoButton';
		model: self;
		updateSelector: #handleWaitingForNoButtonState;
		yourself! !

OldNavigator subclass: #NavigatorStack
	instanceVariableNames: 'navigators'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Navigation'!

!NavigatorStack methodsFor: 'accessing' stamp: 'Jon 12/10/2023 13:08'!
current

	^navigators isEmpty
		ifTrue: [nil]
		ifFalse: [navigators last]! !

!NavigatorStack methodsFor: 'initializing' stamp: 'Jon 12/10/2023 13:06'!
initialize

	navigators := OrderedCollection new.
	^super initialize! !

!NavigatorStack methodsFor: 'stack' stamp: 'Jon 12/10/2023 13:08'!
pop

	navigators isEmpty
		ifFalse: [navigators removeLast]! !

!NavigatorStack methodsFor: 'stack' stamp: 'Jon 12/10/2023 13:06'!
push: aNavigator

	navigators add: aNavigator! !

!NavigatorStack methodsFor: 'updating' stamp: 'Jon 12/10/2023 13:09'!
update

	self current update.
	self current finished
		ifTrue: [self pop]! !

!OldNavigator class methodsFor: 'instance creation' stamp: 'Jon 12/10/2023 17:14'!
on: aRobot

	^self basicNew
		robot: aRobot;
		initialize;
		yourself! !

!OldNavigator methodsFor: 'accessing' stamp: 'Jon 12/10/2023 13:04'!
finished

	^ finished! !

!OldNavigator methodsFor: 'accessing' stamp: 'Jon 12/10/2023 13:04'!
finished: aBoolean

	finished := aBoolean! !

!OldNavigator methodsFor: 'initializing' stamp: 'Jon 12/10/2023 13:03'!
initialize

	finished := false.
! !

!OldNavigator methodsFor: 'accessing' stamp: 'Jon 12/10/2023 13:04'!
robot

	^ robot! !

!OldNavigator methodsFor: 'accessing' stamp: 'Jon 12/10/2023 17:14'!
robot: aRobot

	robot := aRobot.
	robot runIK: self usesIK! !

!OldNavigator methodsFor: 'accessing' stamp: 'Jon 4/26/2024 14:22'!
telemetryDescription

	^self class name! !

!OldNavigator methodsFor: 'testing' stamp: 'Jon 12/10/2023 17:15'!
usesIK

	^true! !

Object subclass: #Orientation
	instanceVariableNames: 'roll pitch yaw sideOffset forwardOffset heightOffset'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Support'!

!Orientation methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:10'!
forwardOffset

	^ forwardOffset! !

!Orientation methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:10'!
forwardOffset: aNumber

	forwardOffset := aNumber! !

!Orientation methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:10'!
heightOffset

	^ heightOffset! !

!Orientation methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:10'!
heightOffset: aNumber

	heightOffset := aNumber! !

!Orientation methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:10'!
pitch

	^ pitch! !

!Orientation methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:10'!
pitch: aNumber

	pitch := aNumber! !

!Orientation methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:10'!
roll

	^ roll! !

!Orientation methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:10'!
roll: aNumber

	roll := aNumber! !

!Orientation methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:10'!
sideOffset

	^ sideOffset! !

!Orientation methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:10'!
sideOffset: aNumber

	sideOffset := aNumber! !

!Orientation methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:10'!
yaw

	^ yaw! !

!Orientation methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:10'!
yaw: aNumber

	yaw := aNumber! !

Object subclass: #Point3D
	instanceVariableNames: 'x y z r'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Support'!

!Point3D class methodsFor: 'instance creation' stamp: 'Jon 10/23/2023 17:50'!
x: xValue y: yValue z: zValue r: rValue

	^self new
		x: xValue;
		y: yValue;
		z: zValue;
		r: rValue;
		yourself! !

!Point3D class methodsFor: 'instance creation' stamp: 'Jon 10/23/2023 17:50'!
zero

	^self x: 0.0 y: 0.0 z: 0.0 r: 0.0! !

!Point3D methodsFor: 'printing' stamp: 'Jon 10/23/2023 18:01'!
printOn: aStream

	aStream
		nextPutAll: self class name;
		nextPutAll: ' (';
		print: x;
		nextPutAll: ', ';
		print: y;
		nextPutAll: ', ';
		print: z;
		nextPutAll: ', ';
		print: r;
		nextPutAll: ')'! !

!Point3D methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:07'!
r

	^ r! !

!Point3D methodsFor: 'accessing' stamp: 'Jon 10/19/2023 21:07'!
r: aNumber

	r := aNumber! !

!Point3D methodsFor: 'accessing' stamp: 'Jon 10/19/2023 20:15'!
x

	^ x! !

!Point3D methodsFor: 'accessing' stamp: 'Jon 10/19/2023 20:15'!
x: aNumber

	x := aNumber! !

!Point3D methodsFor: 'accessing' stamp: 'Jon 10/19/2023 20:15'!
y

	^ y! !

!Point3D methodsFor: 'accessing' stamp: 'Jon 10/19/2023 20:15'!
y: aNumber

	y := aNumber! !

!Point3D methodsFor: 'accessing' stamp: 'Jon 10/19/2023 20:15'!
z

	^ z! !

!Point3D methodsFor: 'accessing' stamp: 'Jon 10/19/2023 20:15'!
z: aNumber

	z := aNumber! !

Object subclass: #PoseTransition
	instanceVariableNames: 'endPose deltas sliceFactors robot cyclesLeft servos currentPose cycleCount'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Support'!

!PoseTransition class methodsFor: 'instance creation' stamp: 'Jon 12/10/2023 17:46'!
on: aRobot to: newPose over: cycleCount

	^self new
		robot: aRobot;
		endPose: newPose;
		cyclesLeft: cycleCount;
		setup;
		yourself! !

!PoseTransition methodsFor: 'execution' stamp: 'Jon 12/10/2023 17:52'!
calculateSliceFactors
	"Calculate s collection of factors that give a nice S-curve result, and add
	together to make 1."

	| end curve sum |
	end := Float pi * 2.
	curve := (0.0 to: end by: (end / cyclesLeft)) collect: [:each |
		(each cos negated + 1.0) / 2.0].
	sum := curve sum.
	^(curve collect: [:each | each / sum]) asOrderedCollection! !

!PoseTransition methodsFor: 'accessing' stamp: 'Jon 12/10/2023 16:23'!
cyclesLeft

	^ cyclesLeft! !

!PoseTransition methodsFor: 'accessing' stamp: 'Jon 12/10/2023 16:23'!
cyclesLeft: aNumber

	cyclesLeft := aNumber! !

!PoseTransition methodsFor: 'accessing' stamp: 'Jon 12/10/2023 16:23'!
deltas

	^ deltas! !

!PoseTransition methodsFor: 'accessing' stamp: 'Jon 12/10/2023 16:23'!
deltas: aCollection

	deltas := aCollection! !

!PoseTransition methodsFor: 'accessing' stamp: 'Jon 12/10/2023 16:23'!
endPose

	^ endPose! !

!PoseTransition methodsFor: 'accessing' stamp: 'Jon 12/10/2023 16:24'!
endPose: aCollection

	endPose := aCollection! !

!PoseTransition methodsFor: 'execution' stamp: 'Jon 12/10/2023 18:54'!
execute

	| sliceFactor |
	self finished
		ifTrue: [^self].

	sliceFactor := sliceFactors at: cycleCount.
	servos withIndexDo: [:eachServo :eachIndex |
		| newPosition |
		newPosition := (currentPose at: eachIndex) + ((deltas at: eachIndex) * sliceFactor).
		currentPose at: eachIndex put: newPosition.
		eachServo desiredPosition: newPosition rounded].
	robot syncServos: servos.
	cycleCount := cycleCount + 1.
	cyclesLeft := cyclesLeft - 1.! !

!PoseTransition methodsFor: 'testing' stamp: 'Jon 12/10/2023 17:10'!
finished

	^cyclesLeft = 0! !

!PoseTransition methodsFor: 'accessing' stamp: 'Jon 12/10/2023 16:23'!
robot

	^ robot! !

!PoseTransition methodsFor: 'accessing' stamp: 'Jon 12/10/2023 17:01'!
robot: aRobot

	robot := aRobot! !

!PoseTransition methodsFor: 'execution' stamp: 'Jon 12/10/2023 17:49'!
setup

	servos := robot servos.
	robot updateServoPositions.
	sliceFactors := self calculateSliceFactors.
	currentPose := (servos collect: [:each | each position]) asArray.
	deltas := (1 to: servos size) collect: [:each | (endPose at: each) - (currentPose at: each)].
	cycleCount := 1.! !

!PoseTransition methodsFor: 'accessing' stamp: 'Jon 12/10/2023 16:23'!
sliceFactors

	^ sliceFactors! !

!PoseTransition methodsFor: 'accessing' stamp: 'Jon 12/10/2023 17:01'!
sliceFactors: aCollection

	sliceFactors := aCollection! !

Object subclass: #Robot
	instanceVariableNames: 'head tail legs interface halfWidth halfLength orientation motion gait sensorManager runIK navigatorClass urcInterface paused voltage navigator running missionStarted'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Robot'!

Robot subclass: #MicroRaptor
	instanceVariableNames: ''
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Robot'!

!MicroRaptor class methodsFor: 'robot definition' stamp: 'Jon 12/26/2023 10:13'!
bodyHalfWidth

	^58.5! !

!MicroRaptor class methodsFor: 'robot definition' stamp: 'Jon 12/26/2023 11:40'!
build
	"MicroRaptor build"

	| joints robot |
	joints := self joints.
	robot := self new
		head: (self headFor: joints);
		tail: (self tailFor: joints);
		legs: (self legsFor: joints);
		halfWidth: self bodyHalfWidth;
		yourself.
	robot head robot: robot.
	robot tail robot: robot.
	robot legs valuesDo: [:eachLeg | eachLeg robot: robot].
	self setLegJointLengths: joints.
	robot
		setupNeutrals;
		setupGait;
		setupParts;
		setupSensors.
	robot servos do: [:each | each robot: robot].
	^robot! !

!MicroRaptor class methodsFor: 'robot definition' stamp: 'Jon 12/26/2023 11:57'!
jointDefinitions
	"MicroRaptor jointDefinitions"

	"servo_id, min, max, resolution, neutral, sign"
	^Dictionary new
		at: 'Left Hip Yaw' put: #(1 0 1023 1024 511 -1);
		at: 'Right Hip Yaw' put: #(2 0 1023 1024 511 1);
		at: 'Left Hip Roll' put: #(3 0 1023 1024 511 -1);
		at: 'Right Hip Roll' put: #(4 0 1023 1024 511 1);
		at: 'Left Hip' put: #(5 0 1023 1024 511 1);
		at: 'Right Hip' put: #(6 0 1023 1024 511 -1);
		at: 'Left Knee' put: #(7 0 1023 1024 511 1);
		at: 'Right Knee' put: #(8 0 1023 1024 511 -1);
		at: 'Left Ankle' put: #(9 0 1023 1024 511 1);
		at: 'Right Ankle' put: #(10 0 1023 1024 511 -1);
		at: 'Head Yaw' put: #(11 0 1023 1024 511 1);
		at: 'Head Pitch' put: #(12 0 1023 1024 511 1);
		at: 'Tail Base' put: #(13 0 1023 1024 511 1);
		at: 'Tail End' put: #(14 0 1023 1024 511 1);
		yourself! !

!MicroRaptor class methodsFor: 'robot definition' stamp: 'Jon 12/27/2023 13:29'!
legsFor: joints

	^Dictionary new
		at: 'Left' put: (MicroRaptorLeg new
			name: 'Left';
			xSign: 1;
			ySign: -1;
			endPosition: (Point3D x: 0 y: 0 z: 195 r: 0);
			addJoint: (joints at: 'Left Hip Yaw');
			addJoint: (joints at: 'Left Hip Roll');
			addJoint: (joints at: 'Left Hip');
			addJoint: (joints at: 'Left Knee');
			addJoint: (joints at: 'Left Ankle'));
		at: 'Right' put: (MicroRaptorLeg new
			name: 'Right';
			xSign: 1;
			ySign: 1;
			endPosition: (Point3D x: 0 y: 0 z: 195 r: 0);
			addJoint: (joints at: 'Right Hip Yaw');
			addJoint: (joints at: 'Right Hip Roll');
			addJoint: (joints at: 'Right Hip');
			addJoint: (joints at: 'Right Knee');
			addJoint: (joints at: 'Right Ankle'));
		yourself! !

!MicroRaptor class methodsFor: 'constants accessing' stamp: 'Jon 12/27/2023 13:29'!
maxForwardSpeed

	^120! !

!MicroRaptor class methodsFor: 'robot definition' stamp: 'Jon 12/21/2023 14:34'!
servoCount

	^14! !

!MicroRaptor class methodsFor: 'robot definition' stamp: 'Jon 12/26/2023 10:09'!
setLegJointLengths: joints

	joints do: [:each |
		(each name endsWith: 'Knee')
			ifTrue: [each length: self shinLength].
		(each name endsWith: 'Hip')
			ifTrue: [each length: self thighLength].
		(each name endsWith: 'Hip Roll')
			ifTrue: [each length: 0].
		(each name endsWith: 'Hip Yaw')
			ifTrue: [each length: 0].
		(each name endsWith: 'Ankle')
			ifTrue: [each length: 0]]! !

!MicroRaptor class methodsFor: 'robot definition' stamp: 'Jon 12/26/2023 10:09'!
shinLength

	^107! !

!MicroRaptor class methodsFor: 'robot definition' stamp: 'Jon 12/22/2023 07:48'!
sittingPose

	^#(511 511 511 511 908 125 1010 7 612 408 392 603 673 788)! !

!MicroRaptor class methodsFor: 'robot definition' stamp: 'Jon 1/2/2024 19:03'!
standingPose

	^#(511 511 511 511 609 413 676 346 576 446 511 480 511 511)! !

!MicroRaptor class methodsFor: 'robot definition' stamp: 'Jon 12/26/2023 10:10'!
thighLength

	^107! !

!MicroRaptor methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:16'!
basicTransitionMs

	^4000! !

!MicroRaptor methodsFor: 'inverse kinematics' stamp: 'Jon 12/26/2023 10:29'!
doBodyIK: leg
	"Compute offsets for the given leg, based on body position & orientation."

	| x y z xOffset yOffset answer cosB sinB cosG sinG cosA sinA totalX totalY |
	x := leg endPosition x + leg gaitGenerator endPosition x.
	y := leg endPosition y + leg gaitGenerator endPosition y.
	z := leg endPosition z + leg gaitGenerator endPosition z.
	xOffset := 0.
	yOffset := halfWidth * leg ySign.
	answer := Point3D new.
	cosB := orientation roll cos.
	sinB := orientation roll sin.
	cosG := orientation pitch cos.
	sinG := orientation pitch sin.
	cosA := (orientation yaw + leg gaitGenerator endPosition r) cos.
	sinA := (orientation yaw + leg gaitGenerator endPosition r) sin.
	totalX := (x + xOffset + orientation forwardOffset) rounded.
	totalY := (y + yOffset + orientation sideOffset) rounded.

	answer
		x: (totalX - ((totalX * cosG * cosA) + (totalY * sinB * sinG * cosA) + (z * cosB * sinG * cosA) - (totalY * cosB * sinA) + (z * sinB * sinA)) + orientation forwardOffset) rounded;
		y: (totalY - ((totalX * cosG * sinA) + (totalY * sinB * sinG * sinA) + (z * cosB * sinG * sinA) + (totalY * cosB * cosA) - (z * sinB * cosA)) + orientation sideOffset) rounded;
		z: (z - ((totalX negated * sinG) + (totalY * sinB * cosG) + (z * cosB * cosG))) rounded.

	^answer! !

!MicroRaptor methodsFor: 'running' stamp: 'Jon 12/26/2023 12:17'!
run

	self log: 'Starting run for demo.'.
"	["
		interface isNil
			ifTrue: [self connect].

		500 milliSeconds wait.
		self log: 'About to stand'.
		self transitionTo: self class standingPose.
		self log: 'Standing'.
		self runWith: (SimpleNavigator on: self).
		self log: 'Done navigation'.
		"self transitionTo: self class standingPose."
		self disconnect"] on: Error do: [:ex |
			| stream |
			stream := (String new: 1000) writeStream.
			ex printVerboseOn: stream.
			self
				log: 'ERROR: ', ex description;
				log: (stream contents copyReplaceAll: String cr with: String lf)]
"! !

!MicroRaptor methodsFor: 'gaits' stamp: 'Jon 12/26/2023 11:42'!
setupGait

	| halfCount |
	gait := Gait on: self named: 'Walk'.
	gait
		stepCount: 40;
		pushStepCount: gait stepCount // 2;
		liftHeight: 25;
		generateSteps.
	halfCount := gait stepCount // 2.
	#('Left' 'Right')
		with: (Array with: 0 with: halfCount)
		do: [:eachName :eachOrder |
			| leg |
			leg := self legNamed: eachName.
			leg
				gait: gait;
				gaitGenerator: (gait generatorNamed: eachName).
			leg gaitGenerator firstStep: eachOrder].
! !

!MicroRaptor methodsFor: 'setup' stamp: 'Jon 12/26/2023 12:15'!
setupSensors

	sensorManager := SensorManager on: self
! !

!Robot class methodsFor: 'constants accessing' stamp: 'Jon 11/5/2023 13:24'!
forwardRotZ

	^0.0! !

!Robot class methodsFor: 'constants accessing' stamp: 'Jon 11/5/2023 13:24'!
frontObstacleTurnLeftSpeed

	^0.5! !

!Robot class methodsFor: 'constants accessing' stamp: 'Jon 11/5/2023 13:24'!
frontObstacleTurnRightSpeed

	^self frontObstacleTurnLeftSpeed negated! !

!Robot class methodsFor: 'constants accessing' stamp: 'Jon 11/5/2023 13:25'!
frontSensorClearObstacle

	^300! !

!Robot class methodsFor: 'constants accessing' stamp: 'Jon 11/5/2023 13:25'!
frontSensorObstacle

	^250! !

!Robot class methodsFor: 'robot definition' stamp: 'Jon 10/16/2023 18:48'!
headFor: joints

	^RobotHead new
		addJoint: (joints at: 'Head Yaw');
		addJoint: (joints at: 'Head Pitch');
		yourself! !

!Robot class methodsFor: 'robot definition' stamp: 'Jon 12/21/2023 14:17'!
joints
	"Roz joints"
	"MicroRaptor joints"

	| joints |
	joints := Dictionary new.
	self jointDefinitions keysAndValuesDo: [:eachKey :eachValue |
		joints at: eachKey put: (RobotJoint new
			name: eachKey;
			servoId: eachValue first;
			min: eachValue second;
			max: eachValue third;
			resolution: eachValue fourth;
			neutral: eachValue fifth;
			sign: eachValue sixth;
			yourself)].

	^joints! !

!Robot class methodsFor: 'logging' stamp: 'Jon 11/27/2023 17:20'!
log: aString

	self log: aString for: 'Robot'! !

!Robot class methodsFor: 'logging' stamp: 'Jon 5/8/2024 07:21'!
log: aString for: owner

	| logFilename |
	logFilename := self logFilename.
	(FileStream isAFileNamed: logFilename)
		ifFalse: [FileStream forceNewFileNamed: logFilename do: [:file | file]].

	FileStream oldFileNamed: logFilename do: [:file |
		file
			setToEnd;
			nextPutAll: Date today yyyymmdd;
			nextPutAll: '|'.
		Time now print24: true on: file.
		file
			nextPutAll: '|';
			nextPutAll: Time millisecondClockValue printString;
			nextPutAll: '|';
			nextPutAll: owner;
			nextPutAll: '|';
			nextPutAll: aString;
			lf].
! !

!Robot class methodsFor: 'logging' stamp: 'Jon 4/28/2024 09:09'!
logFilename

	^(WriteStream on: (String new: 20))
		nextPutAll: 'logs/';
		nextPutAll: Date today yyyymmdd;
		nextPutAll: '-roz.log';
		contents! !

!Robot class methodsFor: 'constants accessing' stamp: 'Jon 11/5/2023 13:23'!
maxForwardSpeed

	^120! !

!Robot class methodsFor: 'constants accessing' stamp: 'Jon 11/5/2023 14:00'!
maxTemperature

	^85! !

!Robot class methodsFor: 'constants accessing' stamp: 'Jon 11/5/2023 14:00'!
minVoltage

	^9.6! !

!Robot class methodsFor: 'constants accessing' stamp: 'Jon 11/5/2023 13:34'!
sideObstacleTurnLeftSpeed

	^0.15! !

!Robot class methodsFor: 'constants accessing' stamp: 'Jon 11/5/2023 13:33'!
sideObstacleTurnRightSpeed

	^self sideObstacleTurnLeftSpeed negated! !

!Robot class methodsFor: 'constants accessing' stamp: 'Jon 11/5/2023 13:25'!
sideSensorObstacle

	^250! !

!Robot class methodsFor: 'constants accessing' stamp: 'Jon 11/5/2023 13:23'!
startForwardSpeed

	^self maxForwardSpeed * 0.2! !

!Robot class methodsFor: 'robot definition' stamp: 'Jon 10/16/2023 18:48'!
tailFor: joints

	^RobotTail new
		addJoint: (joints at: 'Tail Base');
		addJoint: (joints at: 'Tail End');
		yourself! !

!Robot class methodsFor: 'constants accessing' stamp: 'Jon 11/5/2023 13:25'!
turnLeftSpeed

	^0.15! !

!Robot class methodsFor: 'constants accessing' stamp: 'Jon 11/5/2023 13:25'!
turnRightSpeed

	^self turnLeftSpeed negated! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/16/2023 19:02'!
allJoints

	| joints |
	joints := OrderedCollection new
		addAll: head joints;
		addAll: tail joints;
		yourself.
	self legs valuesDo: [:eachLeg | joints addAll: eachLeg joints].
	^joints! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/23/2023 17:05'!
allLegJoints

	| joints |
	joints := OrderedCollection new.
	self legs valuesDo: [:eachLeg | joints addAll: eachLeg joints].
	^joints! !

!Robot methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:16'!
basicTransitionMs

	^2000! !

!Robot methodsFor: 'sensor accessing' stamp: 'Jon 11/5/2023 05:01'!
buttonPressed

	^sensorManager button isPressed! !

!Robot methodsFor: 'sensor accessing' stamp: 'Jon 4/25/2024 16:02'!
checkVoltageAndTemperature: servoId

	| data temperature |
	data := (interface readData: servoId at: Servo voltageControlTableAddress size: 2) value.
	data isNil
		ifTrue: [
			self log: 'Error - failed to read voltage/temperature on servo ', servoId printString.
			^nil].

	voltage := data first / 10.0.
	self log: 'Bus voltage ', voltage printString, ' volts'.
	temperature := data last.
	(self servoWithId: servoId) temperature: temperature.

	voltage < self class minVoltage
		ifTrue: [^#lowVoltage].

	temperature > self class maxTemperature
		ifTrue: [
			self log: 'Error - high temperature found on servo ', servoId printString, ' - ', temperature printString, ' degrees C'.
			^#highTemperature].

	^nil! !

!Robot methodsFor: 'interface' stamp: 'Jon 11/6/2023 14:25'!
connect

	interface := BioloidInterface on: BioloidInterface portName.! !

!Robot methodsFor: 'sensor accessing' stamp: 'Jon 5/14/2024 14:18'!
directHeading

	^sensorManager imu yaw! !

!Robot methodsFor: 'interface' stamp: 'Jon 10/29/2023 12:31'!
disconnect

	interface isNil
		ifTrue: [^self].

	interface close.
	interface := nil! !

!Robot methodsFor: 'inverse kinematics' stamp: 'Jon 12/10/2023 13:38'!
doIK

	legs do: [:each | each doIK].
	head doIK.
	tail doIK.
	[interface syncWritePosition: self servos]
		on: BusError
		do: [:ex | self log: 'ERROR performing SYNC_WRITE - ', ex description]! !

!Robot methodsFor: 'running' stamp: 'Jon 4/25/2024 19:35'!
finish

	[
		self log: 'Done navigation'.
		self disconnect.
		self urcInterface close] on: Error do: [:ex |
			| stream |
			stream := (String new: 1000) writeStream.
			ex printVerboseOn: stream.
			self
				log: 'ERROR: ', ex description;
				log: (stream contents copyReplaceAll: String cr with: String lf)]
! !

!Robot methodsFor: 'movement' stamp: 'Jon 10/21/2023 17:57'!
forwardSpeed

	^motion forwardSpeed! !

!Robot methodsFor: 'movement' stamp: 'Jon 10/29/2023 14:30'!
forwardSpeed: aNumber

	motion forwardSpeed: aNumber! !

!Robot methodsFor: 'sensor accessing' stamp: 'Jon 11/5/2023 05:20'!
frontLeftRange

	^sensorManager frontLeftRange range! !

!Robot methodsFor: 'sensor accessing' stamp: 'Jon 11/5/2023 05:19'!
frontRange

	^sensorManager frontRange range! !

!Robot methodsFor: 'sensor accessing' stamp: 'Jon 12/10/2023 13:28'!
frontRangeSensor

	^sensorManager frontRange! !

!Robot methodsFor: 'sensor accessing' stamp: 'Jon 11/5/2023 05:20'!
frontRightRange

	^sensorManager frontRightRange range! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/19/2023 20:39'!
halfLength

	^halfLength! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/19/2023 20:39'!
halfLength: anInteger

	halfLength := anInteger! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/19/2023 20:39'!
halfWidth

	^halfWidth! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/19/2023 20:39'!
halfWidth: anInteger

	halfWidth := anInteger! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/16/2023 18:48'!
head

	^ head! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/16/2023 18:49'!
head: aRobotHead

	head := aRobotHead! !

!Robot methodsFor: 'sensor accessing' stamp: 'Jon 5/14/2024 14:18'!
heading

	^sensorManager imu averageYaw! !

!Robot methodsFor: 'movement' stamp: 'Jon 11/5/2023 13:29'!
incrementForwardSpeed: amount

	self forwardSpeed: (self forwardSpeed + amount min: self class maxForwardSpeed)! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/16/2023 18:56'!
interface

	^ interface! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/16/2023 18:56'!
interface: aBioloidInterface

	interface := aBioloidInterface! !

!Robot methodsFor: 'testing' stamp: 'Jon 11/26/2023 18:46'!
isFullSpeedForward

	^self forwardSpeed >= self class maxForwardSpeed! !

!Robot methodsFor: 'testing' stamp: 'Jon 10/21/2023 17:55'!
isMoving

	^motion isMoving! !

!Robot methodsFor: 'testing' stamp: 'Jon 4/25/2024 15:51'!
isPaused

	^paused! !

!Robot methodsFor: 'sensor accessing' stamp: 'Jon 11/5/2023 05:19'!
leftRange

	^sensorManager leftRange range! !

!Robot methodsFor: 'sensor accessing' stamp: 'Jon 12/10/2023 13:28'!
leftRangeSensor

	^sensorManager leftRange! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/29/2023 11:20'!
legJointsAndServosInfo

	| stream |
	stream := (String new: 1000) writeStream.
	self allLegJoints do: [:each |
		stream nextPutAll: each legJointAndServoInfo; cr].
	^stream contents! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/21/2023 18:04'!
legNamed: legName

	^legs detect: [:each | each name = legName]! !

!Robot methodsFor: 'accessing' stamp: 'Jon 12/26/2023 11:43'!
legNames

	^legs collect: [:each | each name]! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/23/2023 17:06'!
legServos

	^self allLegJoints collect: [:each | each servo]! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/29/2023 12:38'!
legShortPositions

	| stream |
	stream := (String new: 100) writeStream.
	self allLegJoints
		do: [:each |
			stream 
				print: each servo id; 
				nextPutAll: ': ';
				print: each servo desiredPosition]
		separatedBy: [stream nextPutAll: ', '].
	^stream contents! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/16/2023 18:48'!
legs

	^ legs! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/16/2023 18:49'!
legs: aCollection

	legs := aCollection! !

!Robot methodsFor: 'sensor accessing' stamp: 'Jon 5/14/2024 19:06'!
location

	^sensorManager locationManager position! !

!Robot methodsFor: 'logging' stamp: 'Jon 11/26/2023 17:16'!
log: aString

	self class log: aString! !

!Robot methodsFor: 'running' stamp: 'Jon 5/22/2024 19:12'!
missionStarted

	^missionStarted! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/23/2023 17:43'!
motion

	^motion! !

!Robot methodsFor: 'accessing' stamp: 'Jon 5/24/2024 19:13'!
navigator

	^navigator! !

!Robot methodsFor: 'accessing' stamp: 'Jon 4/25/2024 14:59'!
navigatorClass

	^navigatorClass! !

!Robot methodsFor: 'accessing' stamp: 'Jon 4/25/2024 15:00'!
navigatorClass: aClass

	navigatorClass := aClass! !

!Robot methodsFor: 'sensor accessing' stamp: 'Jon 11/5/2023 13:41'!
obstacleFront

	^self frontRange < self class frontSensorObstacle! !

!Robot methodsFor: 'sensor accessing' stamp: 'Jon 11/5/2023 13:40'!
obstacleLeft

	^self leftRange < self class sideSensorObstacle! !

!Robot methodsFor: 'sensor accessing' stamp: 'Jon 11/5/2023 13:51'!
obstacleLeftFront

	^self frontLeftRange < self class sideSensorObstacle! !

!Robot methodsFor: 'sensor accessing' stamp: 'Jon 11/5/2023 13:40'!
obstacleRight

	^self rightRange < self class sideSensorObstacle! !

!Robot methodsFor: 'sensor accessing' stamp: 'Jon 11/5/2023 13:51'!
obstacleRightFront

	^self frontRightRange < self class sideSensorObstacle! !

!Robot methodsFor: 'accessing' stamp: 'Jon 12/10/2023 13:34'!
orientation

	^orientation! !

!Robot methodsFor: 'accessing' stamp: 'Jon 4/25/2024 15:51'!
pause

	paused := true! !

!Robot methodsFor: 'urc' stamp: 'Jon 5/22/2024 19:17'!
processUrcPacket: aDictionary

	| type |
	self class log: 'Got URC packet: ', aDictionary printString.
	type := aDictionary at: 'type'.

	type = 'MISSION-STATUS'
		ifTrue: [self setMissionStatus: (aDictionary at: 'paused')].

	type = 'MISSION-ENDED'
		ifTrue: [
			navigator finished: true.
			missionStarted := false].

	type = 'MISSION-STARTED'
		ifTrue: [
			self setNavigatorFrom: (aDictionary at: 'mission_name').
			missionStarted := true].
! !

!Robot methodsFor: 'accessing' stamp: 'Jon 11/5/2023 13:48'!
randomCheck

	^(Random seed: Time millisecondClockValue) next < 0.5! !

!Robot methodsFor: 'accessing' stamp: 'Jon 4/25/2024 15:51'!
resume

	paused := false! !

!Robot methodsFor: 'sensor accessing' stamp: 'Jon 11/5/2023 05:19'!
rightRange

	^sensorManager rightRange range! !

!Robot methodsFor: 'sensor accessing' stamp: 'Jon 12/10/2023 13:28'!
rightRangeSensor

	^sensorManager rightRange! !

!Robot methodsFor: 'movement' stamp: 'Jon 11/5/2023 13:43'!
rotateAvoidObstacleLeft

	self rotationSpeed: self class frontObstacleTurnLeftSpeed! !

!Robot methodsFor: 'movement' stamp: 'Jon 11/5/2023 13:48'!
rotateAvoidObstacleRandom

	self rotationSpeed: (self randomCheck
		ifTrue: [self class frontObstacleTurnLeftSpeed]
		ifFalse: [self class frontObstacleTurnRightSpeed])! !

!Robot methodsFor: 'movement' stamp: 'Jon 11/5/2023 13:43'!
rotateAvoidObstacleRight

	self rotationSpeed: self class frontObstacleTurnRightSpeed! !

!Robot methodsFor: 'movement' stamp: 'Jon 10/21/2023 17:57'!
rotationSpeed

	^motion rotationSpeed! !

!Robot methodsFor: 'movement' stamp: 'Jon 10/29/2023 14:30'!
rotationSpeed: aNumber

	motion rotationSpeed: aNumber! !

!Robot methodsFor: 'running' stamp: 'Jon 5/22/2024 20:52'!
run

	[
		[true] whileTrue: [
			self setupToRun.
			missionStarted := false.
			self log: 'Waiting for mission start'.
			[self missionStarted] whileFalse: [
				(Delay forMilliseconds: 100) wait].
			self runWith: (self navigatorClass on: self)]]
		on: Error
		do: [:ex |
			| stream |
			stream := (String new: 1000) writeStream.
			ex printVerboseOn: stream.
			self
				log: 'ERROR: ', ex description;
				log: (stream contents copyReplaceAll: String cr with: String lf)].
	self finish.
! !

!Robot methodsFor: 'accessing' stamp: 'Jon 12/10/2023 17:13'!
runIK

	^runIK! !

!Robot methodsFor: 'accessing' stamp: 'Jon 12/10/2023 17:13'!
runIK: aBoolean

	runIK := aBoolean! !

!Robot methodsFor: 'running' stamp: 'Jon 5/22/2024 21:02'!
runWith: aNavigator

	| cycleTime telemetry |
	telemetry := Metro on: 100.
	cycleTime := 20.
	navigator := aNavigator.
	self log: 'Starting mission: ', navigator name.
	[navigator finished] whileFalse: [
		| time |
		time := Time millisecondsToRun: [
			self isPaused
				ifFalse: [
					self update.
					navigator update.
					telemetry check
						ifTrue: [self sendTelemetryPacket]]].
		(Delay forMilliseconds: (0 max: cycleTime - time)) wait.
		Processor yield].

	self log: 'Finished mission: ', navigator telemetryDescription.! !

!Robot methodsFor: 'sensor accessing' stamp: 'Jon 5/17/2024 20:14'!
sendPingToHead

	interface sendPing: RobotSensor headBoardDeviceId! !

!Robot methodsFor: 'urc' stamp: 'Jon 5/24/2024 19:56'!
sendTelemetryPacket

	| packet location target |
	location := self sensorManager locationManager position.
	target := self navigator targetLocation.
	packet := Dictionary new
		at: 'rv' put: voltage;
		at: 'heading' put: sensorManager imu averageYaw;
		at: 'pos' put: (Array with: location x with: location y);
		at: 't_pos' put: (Array with: target x with: target y);
		at: 't_name' put: self navigator targetName;
		at: 'nav' put: navigator telemetryDescription;
		at: 'obstacle' put: sensorManager obstacleDescription;
		yourself.
	
	self sendUrcPacket: packet! !

!Robot methodsFor: 'urc' stamp: 'Jon 4/25/2024 15:22'!
sendUrcPacket: aDictionary

	urcInterface sendPacket: aDictionary! !

!Robot methodsFor: 'accessing' stamp: 'Jon 11/4/2023 15:06'!
sensorManager

	^sensorManager! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/16/2023 19:06'!
servoWithId: anInteger

	| joint |
	joint := self allJoints detect: [:each | each servo id = anInteger] ifNone: [nil].
	^joint isNil
		ifTrue: [nil]
		ifFalse: [joint servo]! !

!Robot methodsFor: 'accessing' stamp: 'Jon 12/21/2023 14:34'!
servos

	^(1 to: self class servoCount) collect: [:each | self servoWithId: each]! !

!Robot methodsFor: 'urc' stamp: 'Jon 4/25/2024 20:17'!
setMissionStatus: aBoolean

	aBoolean
		ifTrue: [
			self class log: 'Got URC command - pausing'.
			self pause]
		ifFalse: [
			self class log: 'Got URC command - resuming'.
			self resume]! !

!Robot methodsFor: 'urc' stamp: 'Jon 5/22/2024 19:03'!
setNavigatorFrom: missionName

	self navigatorClass: (Dictionary new
		at: 'Wander' put: RandomWalkNavigator;
		at: 'Quick Trip' put: QuickTripNavigator;
		at: 'Simple' put: SimpleNavigator;
		at: 'Lidar Scan' put: LidarScanNavigator;
		at: missionName ifAbsent: [RandomWalkNavigator])! !

!Robot methodsFor: 'setup' stamp: 'Jon 10/29/2023 11:37'!
setupNeutrals
	"All the neutrals are in degrees - convert them to radians."

	self allJoints do: [:each |
		each neutral: (each servo positionToAngle: each neutral)]! !

!Robot methodsFor: 'setup' stamp: 'Jon 10/30/2023 20:00'!
setupParts

	motion := Motion new
		forwardSpeed: 0;
		sideSpeed: 0;
		rotationSpeed: 0;
		yourself.

	orientation := Orientation new
		roll: 0;
		pitch: 0;
		yaw: 0;
		forwardOffset: 0;
		sideOffset: 0;
		heightOffset: 0;
		yourself.

	! !

!Robot methodsFor: 'setup' stamp: 'Jon 12/26/2023 11:40'!
setupSensors
! !

!Robot methodsFor: 'running' stamp: 'Jon 5/22/2024 21:06'!
setupToRun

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

!Robot methodsFor: 'urc' stamp: 'Jon 4/25/2024 19:35'!
setupUrcInterface

	urcInterface := URCInterface on: self.
	urcInterface open: URCInterface portName! !

!Robot methodsFor: 'movement' stamp: 'Jon 10/21/2023 17:57'!
sideSpeed

	^motion sideSpeed! !

!Robot methodsFor: 'movement' stamp: 'Jon 11/5/2023 13:38'!
stop

	self forwardSpeed: 0.
	self rotationSpeed: 0.0! !

!Robot methodsFor: 'interface' stamp: 'Jon 12/10/2023 18:26'!
syncServos: servos

	[self interface syncWritePosition: servos]
		on: BusError
		do: [:ex | self log: 'ERROR performing SYNC_WRITE - ', ex description].
! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/16/2023 18:48'!
tail

	^ tail! !

!Robot methodsFor: 'accessing' stamp: 'Jon 10/16/2023 18:50'!
tail: aRobotTail

	tail := aRobotTail! !

!Robot methodsFor: 'movement' stamp: 'Jon 12/26/2023 10:15'!
transitionTo: aPose

	interface
		transition: self servos
		to: aPose
		in: 60
		over: self basicTransitionMs! !

!Robot methodsFor: 'updating' stamp: 'Jon 5/14/2024 19:45'!
update

	sensorManager update.
	"self log: 'Position: ', sensorManager locationManager position printString."
	self runIK
		ifTrue: [
			self doIK.
			gait doStep].! !

!Robot methodsFor: 'updating' stamp: 'Jon 12/22/2023 07:23'!
updateServoPositions

	| servosNeedingUpdate count |
	servosNeedingUpdate := self servos.
	count := 10.
	[servosNeedingUpdate isEmpty not and: [count > 0]]
		whileTrue: [
			servosNeedingUpdate do: [:each |
				 each updatePositionUsing: interface.
				(Delay forMilliseconds: 2) wait].
			servosNeedingUpdate := servosNeedingUpdate reject: [:each | each position isInteger].
			servosNeedingUpdate notEmpty
				ifTrue: [(Delay forMilliseconds: 10) wait].
			count := count - 1].

	servosNeedingUpdate notEmpty
		ifTrue: [(BusError on: servosNeedingUpdate first position) signal: 'Error updating position of ', servosNeedingUpdate size printString, ' servo(s)'].
! !

!Robot methodsFor: 'updating' stamp: 'Jon 12/22/2023 08:52'!
updateServoTemperatures

	| servosNeedingUpdate count |
	servosNeedingUpdate := self servos.
	count := 10.
	[servosNeedingUpdate isEmpty not and: [count > 0]]
		whileTrue: [
			servosNeedingUpdate do: [:each |
				 each updateTemperatureUsing: interface.
				(Delay forMilliseconds: 2) wait].
			servosNeedingUpdate := servosNeedingUpdate reject: [:each | each position isInteger].
			servosNeedingUpdate notEmpty
				ifTrue: [(Delay forMilliseconds: 10) wait].
			count := count - 1].

	servosNeedingUpdate notEmpty
		ifTrue: [(BusError on: servosNeedingUpdate first position) signal: 'Error updating temperature of ', servosNeedingUpdate size printString, ' servo(s)'].
! !

!Robot methodsFor: 'accessing' stamp: 'Jon 4/25/2024 15:21'!
urcInterface

	^urcInterface! !

!Robot methodsFor: 'accessing' stamp: 'Jon 4/25/2024 15:20'!
urcInterface: aUrcInterface

	urcInterface := aUrcInterface! !

!Robot methodsFor: 'accessing' stamp: 'Jon 4/25/2024 16:02'!
voltage

	^voltage! !

Robot subclass: #Roz
	instanceVariableNames: ''
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Robot'!

!Roz class methodsFor: 'robot definition' stamp: 'Jon 12/21/2023 14:16'!
bodyHalfLength

	^84! !

!Roz class methodsFor: 'robot definition' stamp: 'Jon 12/21/2023 14:16'!
bodyHalfWidth

	^49! !

!Roz class methodsFor: 'robot definition' stamp: 'Jon 4/25/2024 15:00'!
build
	"Roz build"

	| joints robot |
	joints := self joints.
	robot := self new
		head: (self headFor: joints);
		tail: (self tailFor: joints);
		legs: (self legsFor: joints);
		halfWidth: self bodyHalfWidth;
		halfLength: self bodyHalfLength;
		yourself.
	robot head robot: robot.
	robot tail robot: robot.
	robot legs valuesDo: [:eachLeg | eachLeg robot: robot].
	self setLegJointLengths: joints.
	robot
		setupNeutrals;
		setupGait;
		setupParts;
		setupSensors.
	robot servos do: [:each | each robot: robot].
	robot setupNavigator.
	^robot! !

!Roz class methodsFor: 'robot definition' stamp: 'Jon 12/21/2023 14:16'!
coxaLength

	^52! !

!Roz class methodsFor: 'robot definition' stamp: 'Jon 12/21/2023 14:17'!
femurLength

	^68! !

!Roz class methodsFor: 'robot definition' stamp: 'Jon 12/21/2023 14:17'!
jointDefinitions
	"Roz jointDefinitions"

	"servo_id, min, max, resolution, neutral, sign"
	^Dictionary new
		at: 'LF Coxa' put: #(1 411 807 1024 673 -1);
		at: 'RF Coxa' put: #(2 215 611 1024 350 1);
		at: 'LF Femur' put: #(3 170 852 1024 431 -1);
		at: 'RF Femur' put: #(4 170 852 1024 591 1);
		at: 'LF Tibia' put: #(5 237 785 1024 431 1);
		at: 'RF Tibia' put: #(6 237 785 1024 591 -1);
		at: 'LR Coxa' put: #(7 252 672 1024 350 1);
		at: 'RR Coxa' put: #(8 350 828 1024 673 -1);
		at: 'LR Femur' put: #(9 170 852 1024 431 -1);
		at: 'RR Femur' put: #(10 170 852 1024 591 1);
		at: 'LR Tibia' put: #(11 237 785 1024 431 1);
		at: 'RR Tibia' put: #(12 237 785 1024 591 -1);
		at: 'Head Yaw' put: #(13 0 1023 1024 511 1);
		at: 'Tail Base' put: #(14 0 1023 1024 511 1);
		at: 'Tail End' put: #(15 0 1023 1024 511 1);
		at: 'Head Pitch' put: #(16 0 1023 1024 511 1);
		yourself! !

!Roz class methodsFor: 'robot definition' stamp: 'Jon 12/26/2023 10:02'!
legsFor: joints

	^Dictionary new
		at: 'LF' put: (RozLeg new
			name: 'LF';
			xSign: 1;
			ySign: -1;
			endPosition: (Point3D x: 40 y: -100 z: 90 r: 0);
			addJoint: (joints at: 'LF Coxa');
			addJoint: (joints at: 'LF Femur');
			addJoint: (joints at: 'LF Tibia'));
		at: 'RF' put: (RozLeg new
			name: 'RF';
			xSign: 1;
			ySign: 1;
			endPosition: (Point3D x: 40 y: 100 z: 90 r: 0);
			addJoint: (joints at: 'RF Coxa');
			addJoint: (joints at: 'RF Femur');
			addJoint: (joints at: 'RF Tibia'));
		at: 'LR' put: (RozLeg new
			name: 'LR';
			xSign: -1;
			ySign: -1;
			endPosition: (Point3D x: -40 y: -100 z: 90 r: 0);
			addJoint: (joints at: 'LR Coxa');
			addJoint: (joints at: 'LR Femur');
			addJoint: (joints at: 'LR Tibia'));
		at: 'RR' put: (RozLeg new
			name: 'RR';
			xSign: -1;
			ySign: 1;
			endPosition: (Point3D x: -40 y: 100 z: 90 r: 0);
			addJoint: (joints at: 'RR Coxa');
			addJoint: (joints at: 'RR Femur');
			addJoint: (joints at: 'RR Tibia'));
		yourself! !

!Roz class methodsFor: 'robot definition' stamp: 'Jon 12/21/2023 14:23'!
roz

	^self build! !

!Roz class methodsFor: 'robot definition' stamp: 'Jon 12/21/2023 14:34'!
servoCount

	^16! !

!Roz class methodsFor: 'robot definition' stamp: 'Jon 12/21/2023 14:18'!
setLegJointLengths: joints

	joints do: [:each |
		(each name endsWith: 'Coxa')
			ifTrue: [each length: self coxaLength].
		(each name endsWith: 'Femur')
			ifTrue: [each length: self femurLength].
		(each name endsWith: 'Tibia')
			ifTrue: [each length: self tibiaLength]]! !

!Roz class methodsFor: 'robot definition' stamp: 'Jon 12/21/2023 14:18'!
standingPose

	^#(623 402 447 578 446 567 446 649 456 571 445 566 511 511 511 511)! !

!Roz class methodsFor: 'robot definition' stamp: 'Jon 12/21/2023 14:18'!
tibiaLength

	^82! !

!Roz methodsFor: 'inverse kinematics' stamp: 'Jon 12/26/2023 10:28'!
doBodyIK: leg
	"Compute offsets for the given leg, based on body position & orientation."

	| x y z xOffset yOffset answer cosB sinB cosG sinG cosA sinA totalX totalY |
	x := leg endPosition x + leg gaitGenerator endPosition x.
	y := leg endPosition y + leg gaitGenerator endPosition y.
	z := leg endPosition z + leg gaitGenerator endPosition z.
	xOffset := halfLength * leg xSign.
	yOffset := halfWidth * leg ySign.
	answer := Point3D new.
	cosB := orientation roll cos.
	sinB := orientation roll sin.
	cosG := orientation pitch cos.
	sinG := orientation pitch sin.
	cosA := (orientation yaw + leg gaitGenerator endPosition r) cos.
	sinA := (orientation yaw + leg gaitGenerator endPosition r) sin.
	totalX := (x + xOffset + orientation forwardOffset) rounded.
	totalY := (y + yOffset + orientation sideOffset) rounded.

	answer
		x: (totalX - ((totalX * cosG * cosA) + (totalY * sinB * sinG * cosA) + (z * cosB * sinG * cosA) - (totalY * cosB * sinA) + (z * sinB * sinA)) + orientation forwardOffset) rounded;
		y: (totalY - ((totalX * cosG * sinA) + (totalY * sinB * sinG * sinA) + (z * cosB * sinG * sinA) + (totalY * cosB * cosA) - (z * sinB * cosA)) + orientation sideOffset) rounded;
		z: (z - ((totalX negated * sinG) + (totalY * sinB * cosG) + (z * cosB * cosG))) rounded.

	^answer! !

!Roz methodsFor: 'gaits' stamp: 'Jon 12/26/2023 11:41'!
setupGait

	| halfCount |
	gait := Gait on: self named: 'Amble'.
	gait
		stepCount: 40;
		pushStepCount: gait stepCount // 2;
		liftHeight: 25;
		generateSteps.
	halfCount := gait stepCount // 2.
	#('RF' 'LR' 'LF' 'RR')
		with: (Array with: 0 with: 0 with: halfCount with: halfCount)
		do: [:eachName :eachOrder |
			| leg |
			leg := self legNamed: eachName.
			leg
				gait: gait;
				gaitGenerator: (gait generatorNamed: eachName).
			leg gaitGenerator firstStep: eachOrder].
! !

!Roz methodsFor: 'setup' stamp: 'Jon 5/14/2024 19:42'!
setupNavigator

	navigatorClass := QuickTripNavigator! !

!Roz methodsFor: 'setup' stamp: 'Jon 5/14/2024 14:09'!
setupSensors

	| frontRange frontLeftRange frontRightRange leftRange rightRange imu flow sensorGroup locationManager |
	frontRange := RangeSensor on: self named: 'Front'.
	frontLeftRange := RangeSensor on: self named: 'FrontLeft'.
	frontRightRange := RangeSensor on: self named: 'FrontRight'.
	leftRange := RangeSensor on: self named: 'Left'.
	rightRange := RangeSensor on: self named: 'Right'.
	imu := IMUSensor on: self named: 'IMU'.
	flow := FlowSensor on: self named: 'Flow'.
	locationManager := LocationManager on: self.
	"Note that sensorGroup sensor order is important."
	sensorGroup := (SensorGroup on: self named: 'Range')
		addSensor: frontRange;
		addSensor: frontLeftRange;
		addSensor: frontRightRange;
		addSensor: leftRange;
		addSensor: rightRange;
		addSensor: imu;
		addSensor: flow;
		yourself.
	sensorManager := (SensorManager on: self)
		button: (ButtonSensor on: self named: 'Button');
		power: (PowerSensor on: self named: 'Power');
		frontRange: frontRange;
		frontLeftRange: frontLeftRange;
		frontRightRange: frontRightRange;
		leftRange: leftRange;
		rightRange: rightRange;
		imu: imu;
		flow: flow;
		sensorGroup: sensorGroup;
		locationManager: locationManager;
		yourself
! !

Object subclass: #RobotAppendage
	instanceVariableNames: 'robot joints endPosition xSign ySign'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Robot'!

!RobotAppendage methodsFor: 'accessing' stamp: 'Jon 10/16/2023 18:43'!
addJoint: aJoint

	joints add: aJoint! !

!RobotAppendage methodsFor: 'inverse kinematics' stamp: 'Jon 10/19/2023 21:13'!
doIK
	"Default is to do nothing."! !

!RobotAppendage methodsFor: 'accessing' stamp: 'Jon 10/23/2023 17:55'!
endPosition

	^endPosition! !

!RobotAppendage methodsFor: 'accessing' stamp: 'Jon 10/23/2023 17:55'!
endPosition: aPoint3D

	endPosition := aPoint3D! !

!RobotAppendage methodsFor: 'initializing' stamp: 'Jon 10/23/2023 17:53'!
initialize

	joints := OrderedCollection new.
	endPosition := Point3D zero.
! !

!RobotAppendage methodsFor: 'accessing' stamp: 'Jon 10/19/2023 20:14'!
jointNamed: aString

	^joints detect: [:each | each name = aString] ifNone: [nil]! !

!RobotAppendage methodsFor: 'accessing' stamp: 'Jon 10/16/2023 18:41'!
joints

	^ joints! !

!RobotAppendage methodsFor: 'accessing' stamp: 'Jon 10/16/2023 18:41'!
joints: aCollection

	joints := aCollection! !

!RobotAppendage methodsFor: 'accessing' stamp: 'Jon 10/16/2023 18:41'!
robot

	^ robot! !

!RobotAppendage methodsFor: 'accessing' stamp: 'Jon 10/16/2023 18:41'!
robot: aRobot

	robot := aRobot! !

!RobotAppendage methodsFor: 'accessing' stamp: 'Jon 10/16/2023 18:59'!
servoWithId: anInteger

	^joints
		detect: [:each | each servo id = anInteger]
		ifNone: [nil]! !

!RobotAppendage methodsFor: 'accessing' stamp: 'Jon 10/23/2023 17:56'!
xSign

	^xSign! !

!RobotAppendage methodsFor: 'accessing' stamp: 'Jon 10/23/2023 17:56'!
xSign: anInteger

	xSign := anInteger! !

!RobotAppendage methodsFor: 'accessing' stamp: 'Jon 10/23/2023 17:56'!
ySign

	^ySign! !

!RobotAppendage methodsFor: 'accessing' stamp: 'Jon 10/23/2023 17:56'!
ySign: anInteger

	ySign := anInteger! !

RobotAppendage subclass: #RobotHead
	instanceVariableNames: ''
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Robot'!

!RobotHead methodsFor: 'inverse kinematics' stamp: 'Jon 12/26/2023 12:01'!
doIK

	self joints do: [:each | each servo desiredPosition: 511]! !

RobotAppendage subclass: #RobotLeg
	instanceVariableNames: 'name gaitGenerator gait'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Robot'!

RobotLeg subclass: #MicroRaptorLeg
	instanceVariableNames: ''
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Robot'!

!MicroRaptorLeg methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:05'!
ankleJoint

	^self jointNamed: name, ' Ankle'! !

!MicroRaptorLeg methodsFor: 'inverse kinematics' stamp: 'Jon 12/27/2023 21:45'!
doIK

	| request solution |
	gaitGenerator doStep.
	request := robot doBodyIK: self.
	solution := self doLegIK: request.
	(self jointNamed: name, ' Hip') setNextPosition: solution hip.
	(self jointNamed: name, ' Hip Roll') setNextPosition: solution hipRoll.
	(self jointNamed: name, ' Knee') setNextPosition: solution knee.
	(self jointNamed: name, ' Ankle') setNextPosition: solution ankle.
! !

!MicroRaptorLeg methodsFor: 'inverse kinematics' stamp: 'Jon 12/27/2023 21:44'!
doLegIK: request

	| hipJoint kneeJoint ankleJoint answer x y z qSquared q r a aPrime b c hipLengthSquared kneeLengthSquared |
	hipJoint := self hipJoint.
	kneeJoint := self kneeJoint.
	ankleJoint := self ankleJoint.
	answer := IKSolution new.
	x := xSign * (endPosition x + gaitGenerator endPosition x + request x).
	y := ySign * (endPosition y + gaitGenerator endPosition y + request y).
	z := endPosition z + gaitGenerator endPosition z + request z.

	"q is the distance from hip to ankle, aPrime is the angle between thigh and hip-ankle line."
	qSquared := x squared + z squared.
	q := qSquared sqrt.
	r := y arcTan: q.
	answer hipRoll: (self hipRollJoint angleToPosition: r).

	hipLengthSquared := hipJoint length squared.
	kneeLengthSquared := kneeJoint length squared.
	a := x arcTan: z.
	aPrime := ((hipLengthSquared + qSquared - kneeLengthSquared) / (2 * q * hipJoint length)) arcCos.
	answer hip: (hipJoint angleToPosition: aPrime - a).

	"b is the angle between thigh and shin."
	b := ((hipLengthSquared + kneeLengthSquared - qSquared) / (2 * kneeJoint length * hipJoint length)) arcCos.
	answer knee: (kneeJoint angleToPosition: (Float pi - b)).

	"c is the angle between shin and hip-ankle line."
	c := ((qSquared + kneeLengthSquared - hipLengthSquared) / (2 * q * kneeJoint length)) arcCos.
	answer ankle: (ankleJoint angleToPosition: (a + c)).
	^answer
! !

!MicroRaptorLeg methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:05'!
hipJoint

	^self jointNamed: name, ' Hip'! !

!MicroRaptorLeg methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:05'!
hipRollJoint

	^self jointNamed: name, ' Hip Roll'! !

!MicroRaptorLeg methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:05'!
hipYawJoint

	^self jointNamed: name, ' Hip Yaw'! !

!MicroRaptorLeg methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:04'!
kneeJoint

	^self jointNamed: name, ' Knee'! !

!RobotLeg methodsFor: 'accessing' stamp: 'Jon 10/21/2023 18:05'!
gait

	^gait! !

!RobotLeg methodsFor: 'accessing' stamp: 'Jon 10/21/2023 18:05'!
gait: aGait

	gait := aGait! !

!RobotLeg methodsFor: 'accessing' stamp: 'Jon 10/21/2023 18:06'!
gaitGenerator

	^gaitGenerator! !

!RobotLeg methodsFor: 'accessing' stamp: 'Jon 10/21/2023 18:06'!
gaitGenerator: aGaitGenerator

	gaitGenerator := aGaitGenerator! !

!RobotLeg methodsFor: 'accessing' stamp: 'Jon 10/16/2023 18:40'!
name

	^name! !

!RobotLeg methodsFor: 'accessing' stamp: 'Jon 10/16/2023 18:40'!
name: aString

	name := aString! !

!RobotLeg methodsFor: 'printing' stamp: 'Jon 10/29/2023 11:24'!
printOn: aStream

	aStream
		nextPutAll: self class name;
		nextPutAll: ' (';
		nextPutAll: self name;
		nextPutAll: ')'! !

RobotLeg subclass: #RozLeg
	instanceVariableNames: ''
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Robot'!

!RozLeg methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:03'!
coxaJoint

	^self jointNamed: name, ' Coxa'! !

!RozLeg methodsFor: 'inverse kinematics' stamp: 'Jon 12/26/2023 10:01'!
doIK

	| request solution |
	gaitGenerator doStep.
	request := robot doBodyIK: self.
	solution := self doLegIK: request.
	(self jointNamed: name, ' Coxa') setNextPosition: solution coxa.
	(self jointNamed: name, ' Femur') setNextPosition: solution femur.
	(self jointNamed: name, ' Tibia') setNextPosition: solution tibia.
! !

!RozLeg methodsFor: 'inverse kinematics' stamp: 'Jon 12/26/2023 10:01'!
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
      q2 := (d1 asFloat / d2) arcCos.
      answer femur: (femurJoint angleToPosition: q1 + q2).

      "and tibia angle from femur..."
      d1 := femurJoint length squared - im squared + tibiaJoint length squared.
      d2 := 2 * tibiaJoint length * femurJoint length.
      piDiv2 := Float pi / 2.
      answer tibia: (tibiaJoint angleToPosition: (d1 asFloat / d2) arcCos - piDiv2).

	^answer
! !

!RozLeg methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:03'!
femurJoint

	^self jointNamed: name, ' Femur'! !

!RozLeg methodsFor: 'accessing' stamp: 'Jon 12/26/2023 10:03'!
tibiaJoint

	^self jointNamed: name, ' Tibia'! !

RobotAppendage subclass: #RobotTail
	instanceVariableNames: ''
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Robot'!

!RobotTail methodsFor: 'inverse kinematics' stamp: 'Jon 12/26/2023 12:01'!
doIK

	self joints do: [:each | each servo desiredPosition: 511]! !

Object subclass: #RobotJoint
	instanceVariableNames: 'name servo min max neutral sign conversionRatio length'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Robot'!

!RobotJoint methodsFor: 'conversion' stamp: 'Jon 10/29/2023 11:29'!
angleToPosition: angle

	| neutralBodyAngle servoAngle |
	neutralBodyAngle := sign * angle + neutral.
	servoAngle := servo angleToPosition: neutralBodyAngle.
	^(servoAngle max: min) min: max! !

!RobotJoint methodsFor: 'accessing' stamp: 'Jon 10/29/2023 11:20'!
legJointAndServoInfo

	^(String new: 100) writeStream
		nextPutAll: self name;
		nextPutAll: ' (id=';
		print: servo id;
		nextPutAll: ', pos=';
		print: servo position;
		nextPutAll: ', goal_pos=';
		print: servo desiredPosition;
		nextPutAll: ', min=';
		print: min;
		nextPutAll: ', max=';
		print: max;
		nextPutAll: ')';
		contents! !

!RobotJoint methodsFor: 'accessing' stamp: 'Jon 10/19/2023 20:28'!
length

	^length! !

!RobotJoint methodsFor: 'accessing' stamp: 'Jon 10/19/2023 20:28'!
length: aNumber

	length := aNumber! !

!RobotJoint methodsFor: 'accessing' stamp: 'Jon 10/8/2023 08:33'!
max

	^ max! !

!RobotJoint methodsFor: 'accessing' stamp: 'Jon 10/8/2023 08:33'!
max: anInteger

	max := anInteger! !

!RobotJoint methodsFor: 'accessing' stamp: 'Jon 10/8/2023 08:33'!
min

	^ min! !

!RobotJoint methodsFor: 'accessing' stamp: 'Jon 10/8/2023 08:33'!
min: anInteger

	min := anInteger! !

!RobotJoint methodsFor: 'accessing' stamp: 'Jon 10/8/2023 08:35'!
name

	^name! !

!RobotJoint methodsFor: 'accessing' stamp: 'Jon 10/8/2023 08:35'!
name: aString

	name := aString! !

!RobotJoint methodsFor: 'accessing' stamp: 'Jon 10/8/2023 08:33'!
neutral

	^ neutral! !

!RobotJoint methodsFor: 'accessing' stamp: 'Jon 10/8/2023 08:34'!
neutral: anInteger

	neutral := anInteger! !

!RobotJoint methodsFor: 'conversion' stamp: 'Jon 10/23/2023 18:38'!
positionToAngle: position

	| servoAngle |
	servoAngle := servo positionToAngle: position.
	^(servoAngle - neutral) * sign! !

!RobotJoint methodsFor: 'printing' stamp: 'Jon 10/8/2023 08:39'!
printOn: aStream

	aStream
		nextPutAll: self class name;
		nextPutAll: ' (';
		nextPutAll: self name;
		nextPutAll: ')'! !

!RobotJoint methodsFor: 'accessing' stamp: 'Jon 10/8/2023 08:37'!
resolution

	^servo resolution! !

!RobotJoint methodsFor: 'accessing' stamp: 'Jon 10/23/2023 18:33'!
resolution: anInteger

	servo resolution: anInteger! !

!RobotJoint methodsFor: 'accessing' stamp: 'Jon 10/8/2023 08:33'!
servo

	^ servo! !

!RobotJoint methodsFor: 'accessing' stamp: 'Jon 10/8/2023 08:34'!
servo: aServo

	servo := aServo! !

!RobotJoint methodsFor: 'accessing' stamp: 'Jon 10/8/2023 08:34'!
servoId: anInteger

	self servo: (Servo id: anInteger)! !

!RobotJoint methodsFor: 'accessing' stamp: 'Jon 10/23/2023 18:39'!
setNextPosition: position

	servo desiredPosition: position rounded! !

!RobotJoint methodsFor: 'accessing' stamp: 'Jon 10/8/2023 08:33'!
sign

	^ sign! !

!RobotJoint methodsFor: 'accessing' stamp: 'Jon 10/8/2023 08:34'!
sign: anInteger

	sign := anInteger! !

Object subclass: #RobotSensor
	instanceVariableNames: 'robot name id offset'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Sensors'!

RobotSensor subclass: #ButtonSensor
	instanceVariableNames: 'pressed'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Sensors'!

!ButtonSensor class methodsFor: 'accessing' stamp: 'Jon 11/4/2023 14:52'!
controlTableAddress

	^31! !

!ButtonSensor class methodsFor: 'accessing' stamp: 'Jon 11/4/2023 14:52'!
deviceId

	^self powerBoardDeviceId! !

!ButtonSensor methodsFor: 'initializing' stamp: 'Jon 10/30/2023 20:12'!
initialize

	pressed := false! !

!ButtonSensor methodsFor: 'testing' stamp: 'Jon 10/30/2023 20:13'!
isPressed

	^pressed! !

!ButtonSensor methodsFor: 'updating' stamp: 'Jon 11/26/2023 18:12'!
update

	| value |
	value := [robot interface readOneByteRegister: id at: offset]
		on: BusError 
		do: [:ex |
			Robot log: 'Error reading button sensor: ', ex description.
			ex return: nil].

	pressed := value = 0! !

RobotSensor subclass: #FlowSensor
	instanceVariableNames: 'x y'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Sensors'!

!FlowSensor class methodsFor: 'accessing' stamp: 'Jon 11/4/2023 14:54'!
controlTableAddress

	^42! !

!FlowSensor class methodsFor: 'accessing' stamp: 'Jon 11/5/2023 05:09'!
controlTableSize

	^4! !

!FlowSensor class methodsFor: 'accessing' stamp: 'Jon 11/4/2023 14:53'!
deviceId

	^self headBoardDeviceId! !

!FlowSensor methodsFor: 'updating' stamp: 'Jon 4/26/2024 14:30'!
update

	| bytes |
	bytes := [(robot interface readData: id at: offset size: 4) value]
		on: BusError 
		do: [:ex |
			Robot log: 'Error reading flow sensor: ', ex description for: 'Sensor'.
			ex return: nil].
	bytes isNil
		ifTrue: [^self].

	self updateFrom: bytes at: 1! !

!FlowSensor methodsFor: 'updating' stamp: 'Jon 11/30/2023 21:32'!
updateFrom: bytes at: index

	x := bytes int16At: index.
	y := bytes int16At: index + 2.! !

!FlowSensor methodsFor: 'accessing' stamp: 'Jon 11/5/2023 05:15'!
x

	^ x! !

!FlowSensor methodsFor: 'accessing' stamp: 'Jon 11/5/2023 05:15'!
x: anInteger

	x := anInteger! !

!FlowSensor methodsFor: 'accessing' stamp: 'Jon 11/5/2023 05:15'!
y

	^ y! !

!FlowSensor methodsFor: 'accessing' stamp: 'Jon 11/5/2023 05:15'!
y: anInteger

	y := anInteger! !

RobotSensor subclass: #IMUSensor
	instanceVariableNames: 'pitch roll yaw yawHistory'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Sensors'!

!IMUSensor class methodsFor: 'accessing' stamp: 'Jon 5/29/2024 19:42'!
calibrationControlTableAddress

	^46! !

!IMUSensor class methodsFor: 'accessing' stamp: 'Jon 11/4/2023 14:54'!
controlTableAddress

	^36! !

!IMUSensor class methodsFor: 'accessing' stamp: 'Jon 11/5/2023 05:09'!
controlTableSize

	^6! !

!IMUSensor class methodsFor: 'accessing' stamp: 'Jon 11/4/2023 14:53'!
deviceId

	^self headBoardDeviceId! !

!IMUSensor methodsFor: 'accessing' stamp: 'Jon 11/27/2023 18:03'!
averageYaw

	^yawHistory isEmpty
		ifTrue: [-10000]
		ifFalse: [yawHistory average rounded]! !

!IMUSensor methodsFor: 'initializing' stamp: 'Jon 10/30/2023 20:19'!
initialize

	yawHistory := RingBuffer new: 10.! !

!IMUSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 20:18'!
pitch

	^ pitch! !

!IMUSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 20:18'!
pitch: anInteger

	pitch := anInteger! !

!IMUSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 20:18'!
roll

	^ roll! !

!IMUSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 20:18'!
roll: anInteger

	roll := anInteger! !

!IMUSensor methodsFor: 'updating' stamp: 'Jon 5/29/2024 19:40'!
startCalibration

	| bytes |
	bytes := [(robot interface writeOneByteRegister: id at: self class calibrationControlTableAddress data: 1) value]
		on: BusError 
		do: [:ex |
			Robot log: 'Error starting imu calibration: ', ex description for: 'Sensor'.
			ex return: nil].
	bytes isNil
		ifTrue: [^self].
! !

!IMUSensor methodsFor: 'updating' stamp: 'Jon 4/26/2024 14:29'!
update

	| bytes |
	bytes := [(robot interface readData: id at: offset size: 6) value]
		on: BusError 
		do: [:ex |
			Robot log: 'Error reading imu sensor: ', ex description for: 'Sensor'.
			ex return: nil].
	bytes isNil
		ifTrue: [^self].

	self updateFrom: bytes at: 1! !

!IMUSensor methodsFor: 'updating' stamp: 'Jon 11/30/2023 21:32'!
updateFrom: bytes at: index

	pitch := bytes int16At: index.
	roll := bytes int16At: index + 2.
	yaw := bytes int16At: index + 4.
	yawHistory add: yaw.! !

!IMUSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 20:18'!
yaw

	^ yaw! !

!IMUSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 20:18'!
yaw: anInteger

	yaw := anInteger! !

!IMUSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 20:18'!
yawHistory

	^ yawHistory! !

!IMUSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 20:19'!
yawHistory: aRingBuffer

	yawHistory := aRingBuffer! !

RobotSensor subclass: #PowerSensor
	instanceVariableNames: 'wall'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Sensors'!

!PowerSensor class methodsFor: 'accessing' stamp: 'Jon 11/4/2023 15:05'!
controlTableAddress

	^29! !

!PowerSensor class methodsFor: 'accessing' stamp: 'Jon 11/4/2023 14:53'!
deviceId

	^self powerBoardDeviceId! !

!PowerSensor methodsFor: 'initializing' stamp: 'Jon 10/30/2023 20:12'!
initialize

	wall := true! !

!PowerSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 20:13'!
status

	^wall
		ifTrue: ['wall']
		ifFalse: ['battery']! !

!PowerSensor methodsFor: 'updating' stamp: 'Jon 4/25/2024 21:06'!
update

	| value |
	value := [robot interface readOneByteRegister: id at: offset]
		on: BusError 
		do: [:ex |
			Robot log: 'Error reading power sensor: ', ex description for: 'Power'.
			ex return: nil].
	wall := value = 1.
! !

RobotSensor subclass: #RangeSensor
	instanceVariableNames: 'range history'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Sensors'!

!RangeSensor class methodsFor: 'accessing' stamp: 'Jon 11/4/2023 14:59'!
controlTableAddressFrom: aString

	^Dictionary new
		at: 'Front' put: 26;
		at: 'FrontLeft' put: 28;
		at: 'FrontRight' put: 30;
		at: 'Left' put: 32;
		at: 'Right' put: 34;
		at: aString! !

!RangeSensor class methodsFor: 'accessing' stamp: 'Jon 11/5/2023 05:09'!
controlTableSize

	^2! !

!RangeSensor class methodsFor: 'accessing' stamp: 'Jon 11/4/2023 14:53'!
deviceId

	^self headBoardDeviceId! !

!RangeSensor class methodsFor: 'instance creation' stamp: 'Jon 11/4/2023 14:58'!
on: aRobot named: aString

	^self 
		on: aRobot 
		named: aString 
		id: self deviceId 
		offset: (self controlTableAddressFrom: aString)! !

!RangeSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 19:41'!
history

	^ history! !

!RangeSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 19:41'!
history: aRingBuffer

	history := aRingBuffer! !

!RangeSensor methodsFor: 'initializing' stamp: 'Jon 10/30/2023 20:08'!
initialize

	history := RingBuffer new: 5.
	! !

!RangeSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 19:41'!
range

	^ range! !

!RangeSensor methodsFor: 'accessing' stamp: 'Jon 10/31/2023 19:11'!
setRange: aNumber

	history add: aNumber.
	range := history average rounded.! !

!RangeSensor methodsFor: 'updating' stamp: 'Jon 11/27/2023 17:24'!
update

	| value |
	value := [robot interface readTwoByteRegister: id at: offset]
		on: BusError 
		do: [:ex |
			Robot log: 'Error reading range sensor: ', ex description for: 'Sensor'.
			ex return: nil].
	value isNil
		ifFalse: [self setRange: value].
! !

!RangeSensor methodsFor: 'updating' stamp: 'Jon 11/5/2023 05:13'!
updateFrom: bytes at: index

	self setRange: (bytes uint16At: index)! !

!RobotSensor class methodsFor: 'accessing' stamp: 'Jon 11/4/2023 14:51'!
controlTableAddress

	^self subclassResponsibility! !

!RobotSensor class methodsFor: 'accessing' stamp: 'Jon 11/4/2023 14:51'!
deviceId

	^self subclassResponsibility! !

!RobotSensor class methodsFor: 'accessing' stamp: 'Jon 11/4/2023 14:52'!
headBoardDeviceId

	^131! !

!RobotSensor class methodsFor: 'instance creation' stamp: 'Jon 11/4/2023 14:50'!
on: aRobot named: aString

	^self 
		on: aRobot 
		named: aString 
		id: self deviceId 
		offset: self controlTableAddress! !

!RobotSensor class methodsFor: 'instance creation' stamp: 'Jon 10/30/2023 20:07'!
on: aRobot named: aString id: deviceId offset: controlTableAddress

	^self new
		robot: aRobot;
		name: aString;
		id: deviceId;
		offset: controlTableAddress;
		yourself! !

!RobotSensor class methodsFor: 'accessing' stamp: 'Jon 11/4/2023 14:52'!
powerBoardDeviceId

	^132! !

!RobotSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 20:06'!
id

	^id! !

!RobotSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 20:06'!
id: anInteger

	id := anInteger! !

!RobotSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 20:06'!
name

	^name! !

!RobotSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 20:06'!
name: aString

	name := aString! !

!RobotSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 20:07'!
offset

	^ offset! !

!RobotSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 20:07'!
offset: anInteger

	offset := anInteger! !

!RobotSensor methodsFor: 'printing' stamp: 'Jon 10/30/2023 20:08'!
printOn: aStream

	aStream
		nextPutAll: self class name;
		nextPutAll: ' (';
		nextPutAll: self name;
		nextPutAll: ')'! !

!RobotSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 20:07'!
robot

	^ robot! !

!RobotSensor methodsFor: 'accessing' stamp: 'Jon 10/30/2023 20:07'!
robot: aRobot

	robot := aRobot! !

RobotSensor subclass: #SensorGroup
	instanceVariableNames: 'sensors'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Sensors'!

!SensorGroup class methodsFor: 'accessing' stamp: 'Jon 11/4/2023 14:54'!
controlTableAddress

	^26! !

!SensorGroup class methodsFor: 'accessing' stamp: 'Jon 11/5/2023 05:08'!
controlTableSize

	^20! !

!SensorGroup class methodsFor: 'accessing' stamp: 'Jon 11/4/2023 14:53'!
deviceId

	^self headBoardDeviceId! !

!SensorGroup methodsFor: 'accessing' stamp: 'Jon 11/5/2023 05:08'!
addSensor: aRangeSensor
	"Note that sensors need to be added in the same order they appear in the control table."

	sensors add: aRangeSensor! !

!SensorGroup methodsFor: 'initializing' stamp: 'Jon 10/30/2023 19:59'!
initialize

	sensors := OrderedCollection new.! !

!SensorGroup methodsFor: 'accessing' stamp: 'Jon 10/30/2023 19:46'!
sensors

	^ sensors! !

!SensorGroup methodsFor: 'accessing' stamp: 'Jon 10/30/2023 19:46'!
sensors: aCollection

	sensors := aCollection! !

!SensorGroup methodsFor: 'updating' stamp: 'Jon 5/17/2024 20:34'!
update

	| bytes index |
	bytes := [(robot interface readData: id at: offset size: self class controlTableSize) value]
		on: BusError do: [:ex | 
			Robot log: 'ERROR reading sensor group data - ', ex description for: 'Sensor'.
			ex return: nil].
	bytes isNil
		ifTrue: [
			Robot log: 'WARNING: got no data from head sensor read...' for: 'Sensor'.
			^self].

	index := 1.
	sensors do: [:eachSensor |
		eachSensor updateFrom: bytes at: index.
		index := index + eachSensor class controlTableSize].
! !

Object subclass: #SensorManager
	instanceVariableNames: 'robot frontRange frontLeftRange frontRightRange leftRange rightRange imu flow sensorGroup button power locationManager'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Sensors'!

!SensorManager class methodsFor: 'instance creation' stamp: 'Jon 11/4/2023 14:47'!
on: aRobot

	^self new
		robot: aRobot;
		yourself! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 12:29'!
button

	^ button! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 12:29'!
button: aButtonSensor

	button := aButtonSensor! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 12:29'!
flow

	^ flow! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 12:29'!
flow: aFlowSensor

	flow := aFlowSensor! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 12:29'!
frontLeftRange

	^ frontLeftRange! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 12:30'!
frontLeftRange: aRangeSensor

	frontLeftRange := aRangeSensor! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 12:29'!
frontRange

	^ frontRange! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 12:30'!
frontRange: aRangeSensor

	frontRange := aRangeSensor! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 12:29'!
frontRightRange

	^ frontRightRange! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 12:30'!
frontRightRange: aRangeSensor

	frontRightRange := aRangeSensor! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 12:29'!
imu

	^ imu! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 14:45'!
imu: anIMUSensor

	imu := anIMUSensor! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 12:29'!
leftRange

	^ leftRange! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 12:30'!
leftRange: aRangeSensor

	leftRange := aRangeSensor! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 5/14/2024 14:08'!
locationManager

	^locationManager! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 5/14/2024 14:08'!
locationManager: aLocationManager

	locationManager := aLocationManager! !

!SensorManager methodsFor: 'logging' stamp: 'Jon 11/30/2023 21:18'!
logSensors

	| stream |
	stream := (String new: 100) writeStream.
	stream
		nextPutAll: 'F: ';
		print: self frontRange range;
		nextPutAll: ' FL: ';
		print: self frontLeftRange range;
		nextPutAll: ' FR: ';
		print: self frontRightRange range;
		nextPutAll: ' L: ';
		print: self leftRange range;
		nextPutAll: ' R: ';
		print: self rightRange range;
		nextPutAll: ' IMU yaw: ';
		print: self imu averageYaw;
		nextPutAll: ' Flow x: ';
		print: self flow x;
		nextPutAll: ' y: ';
		print: self flow y.
	Robot log: stream contents for: 'SensorManager'! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 5/14/2024 21:19'!
obstacleDescription

	^'-----'
"	| stream |
	stream := WriteStream on: (String new: 10).
	self rangeSensors do: [:each |
		stream nextPutAll: (each range < Robot frontSensorObstacle
			ifTrue: ['O']
			ifFalse: ['-'])].
	^stream contents"! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 12:29'!
power

	^ power! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 14:46'!
power: aPowerSensor

	power := aPowerSensor! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 4/25/2024 16:14'!
rangeSensors

	^Array
		with: self leftRange
		with: self frontLeftRange
		with: self frontRange
		with: self frontRightRange
		with: self rightRange! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 12:29'!
rightRange

	^ rightRange! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 12:30'!
rightRange: aRangeSensor

	rightRange := aRangeSensor! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 12:29'!
robot

	^ robot! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/4/2023 14:46'!
robot: aRobot

	robot := aRobot! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/5/2023 05:06'!
sensorGroup

	^ sensorGroup! !

!SensorManager methodsFor: 'accessing' stamp: 'Jon 11/5/2023 05:06'!
sensorGroup: aSensorGroup

	sensorGroup := aSensorGroup! !

!SensorManager methodsFor: 'updating' stamp: 'Jon 5/14/2024 18:24'!
update

	self sensorGroup notNil
		ifTrue: [self sensorGroup update].

	self locationManager update.

	"self button notNil
		ifTrue: [self button update].
	self power notNil
		ifTrue: [self power update]."
	"self logSensors."! !

Object subclass: #Servo
	instanceVariableNames: 'id resolution position desiredPosition servo conversionRatio temperature robot'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Robot'!

!Servo class methodsFor: 'instance creation' stamp: 'Jon 10/8/2023 08:36'!
id: anInteger

	^self new
		id: anInteger;
		resolution: 1024;
		yourself! !

!Servo class methodsFor: 'accessing' stamp: 'Jon 11/5/2023 13:57'!
temperatureControlTableAddress

	^43! !

!Servo class methodsFor: 'accessing' stamp: 'Jon 11/5/2023 13:56'!
voltageControlTableAddress

	^42! !

!Servo methodsFor: 'converting' stamp: 'Jon 10/23/2023 18:33'!
angleToPosition: angle

	^(angle * conversionRatio) asInteger! !

!Servo methodsFor: 'updating' stamp: 'Jon 12/21/2023 13:27'!
changeIdTo: newId using: aBioloidInterface

	[
		| confirm |
		aBioloidInterface writeOneByteRegister: id at: aBioloidInterface class axId data: newId.
		(Delay forMilliseconds: 500) wait.
		confirm := aBioloidInterface readOneByteRegister: newId at: aBioloidInterface class axId.
		confirm = newId
			ifFalse: [self error: 'ERROR Changing ID from ', id printString, ' to ', newId].
		id := newId.		
	]
		on: BusError do: [:ex | 
			Robot log: 'ERROR Changing ID from ', id printString, ' to ', newId, ' - ', ex description]! !

!Servo methodsFor: 'updating' stamp: 'Jon 12/22/2023 08:18'!
controlTableUsing: aBioloidInterface

	| bytes |
	bytes := aBioloidInterface readData: id at: 0 size: 50 timeout: 100.
	bytes := bytes isError
		ifTrue: [^(BusError on: bytes error) signal: 'Error reading control table of servo ', self id printString]
		ifFalse: [bytes value].

	^Dictionary new
		at: 0 put: (Array with: 'Model Number' with: (bytes uint16At: 1));
		at: 2 put: (Array with: 'Firmware Version' with: (bytes uint8At: 3));
		at: 3 put: (Array with: 'ID' with: (bytes uint8At: 4));
		at: 4 put: (Array with: 'Baud Rate' with: (bytes uint8At: 5));
		at: 5 put: (Array with: 'Return Delay Time' with: (bytes uint8At: 6));
		at: 6 put: (Array with: 'CW Angle Limit' with: (bytes uint16At: 7));
		at: 8 put: (Array with: 'CCW Angle Limit' with: (bytes uint16At: 9));
		at: 11 put: (Array with: 'Temperature Limit' with: (bytes uint8At: 12));
		at: 12 put: (Array with: 'Min Voltage Limit' with: (bytes uint8At: 13));
		at: 13 put: (Array with: 'Max Voltage Limit' with: (bytes uint8At: 14));
		at: 14 put: (Array with: 'Max Torque' with: (bytes uint16At: 15));
		at: 16 put: (Array with: 'Status Return Level' with: (bytes uint8At: 17));
		at: 17 put: (Array with: 'Alarm LED' with: (bytes uint8At: 18));
		at: 18 put: (Array with: 'Shutdown' with: (bytes uint8At: 19));

		at: 24 put: (Array with: 'Torque Enable' with: (bytes uint8At: 25));
		at: 25 put: (Array with: 'LED' with: (bytes uint8At: 26));
		at: 26 put: (Array with: 'CW Compliance Margin' with: (bytes uint8At: 27));
		at: 27 put: (Array with: 'CCW Compliance Margin' with: (bytes uint8At: 28));
		at: 28 put: (Array with: 'CW Compliance Slope' with: (bytes uint8At: 29));
		at: 29 put: (Array with: 'CCW Compliance Slope' with: (bytes uint8At: 30));
		at: 30 put: (Array with: 'Goal Position' with: (bytes uint16At: 31));
		at: 32 put: (Array with: 'Moving Speed' with: (bytes uint16At: 33));
		at: 34 put: (Array with: 'Torque Limit' with: (bytes uint16At: 35));
		at: 36 put: (Array with: 'Present Position' with: (bytes uint16At: 37));
		at: 38 put: (Array with: 'Present Speed' with: (bytes uint16At: 39));
		at: 40 put: (Array with: 'Present Load' with: (bytes uint16At: 41));
		at: 42 put: (Array with: 'Present Voltage' with: (bytes uint8At: 43));
		at: 43 put: (Array with: 'Present Temperature' with: (bytes uint8At: 44));
		at: 44 put: (Array with: 'Registered' with: (bytes uint8At: 45));
		at: 46 put: (Array with: 'Moving' with: (bytes uint8At: 47));
		at: 47 put: (Array with: 'Lock' with: (bytes uint8At: 48));
		at: 48 put: (Array with: 'Punch' with: (bytes uint16At: 49));
		yourself
! !

!Servo methodsFor: 'accessing' stamp: 'Jon 11/5/2023 13:59'!
conversionRatio

	^ conversionRatio! !

!Servo methodsFor: 'accessing' stamp: 'Jon 11/5/2023 13:59'!
conversionRatio: anObject

	conversionRatio := anObject.! !

!Servo methodsFor: 'accessing' stamp: 'Jon 10/12/2023 19:48'!
desiredPosition

	^desiredPosition! !

!Servo methodsFor: 'accessing' stamp: 'Jon 10/12/2023 19:48'!
desiredPosition: anInteger

	desiredPosition := anInteger! !

!Servo methodsFor: 'updating' stamp: 'Jon 12/21/2023 13:24'!
flashLedUsing: aBioloidInterface

	[
		aBioloidInterface writeOneByteRegister: id at: aBioloidInterface class axLed data: 1.
		(Delay forMilliseconds: 500) wait.
		aBioloidInterface writeOneByteRegister: id at: aBioloidInterface class axLed data: 0.
	]
		on: BusError do: [:ex | 
			Robot log: 'ERROR Flashing LED for ', id printString, ' - ', ex description]! !

!Servo methodsFor: 'accessing' stamp: 'Jon 10/8/2023 08:36'!
id

	^ id! !

!Servo methodsFor: 'accessing' stamp: 'Jon 10/8/2023 08:36'!
id: anInteger

	id := anInteger! !

!Servo methodsFor: 'accessing' stamp: 'Jon 10/8/2023 08:36'!
position

	^ position! !

!Servo methodsFor: 'accessing' stamp: 'Jon 10/8/2023 08:36'!
position: anInteger

	position := anInteger! !

!Servo methodsFor: 'converting' stamp: 'Jon 10/23/2023 18:36'!
positionToAngle: position

	^position / conversionRatio! !

!Servo methodsFor: 'printing' stamp: 'Jon 10/8/2023 08:39'!
printOn: aStream

	aStream
		nextPutAll: self class name;
		nextPutAll: ' (';
		nextPutAll: self id printString;
		nextPutAll: ')'! !

!Servo methodsFor: 'converting' stamp: 'Jon 10/19/2023 20:01'!
radiansToServo: radians

	^resolution = 4096
		ifTrue: [((radians * 100) / 51 * 25) asInteger]
		ifFalse: [((radians * 100) / 51 * 100) asInteger]! !

!Servo methodsFor: 'accessing' stamp: 'Jon 10/8/2023 08:36'!
resolution

	^ resolution! !

!Servo methodsFor: 'accessing' stamp: 'Jon 10/23/2023 18:40'!
resolution: anInteger

	| resolutionFactor servoFullDegrees |
	resolution := anInteger.
	resolutionFactor := anInteger / 1024.0.
	servoFullDegrees := 300.
	conversionRatio := 180 / Float pi * (1024 * resolutionFactor - 1) / servoFullDegrees! !

!Servo methodsFor: 'accessing' stamp: 'Jon 11/6/2023 15:21'!
robot

	^ robot! !

!Servo methodsFor: 'accessing' stamp: 'Jon 11/6/2023 15:21'!
robot: aRobot

	robot := aRobot! !

!Servo methodsFor: 'accessing' stamp: 'Jon 11/5/2023 13:59'!
servo

	^ servo! !

!Servo methodsFor: 'accessing' stamp: 'Jon 11/5/2023 13:59'!
servo: anObject

	servo := anObject.! !

!Servo methodsFor: 'accessing' stamp: 'Jon 11/5/2023 13:59'!
temperature

	^ temperature! !

!Servo methodsFor: 'accessing' stamp: 'Jon 11/5/2023 13:59'!
temperature: anInteger

	temperature := anInteger! !

!Servo methodsFor: 'updating' stamp: 'Jon 12/22/2023 07:27'!
turnOffLedUsing: aBioloidInterface

	[aBioloidInterface writeOneByteRegister: id at: aBioloidInterface class axLed data: 0]
		on: BusError do: [:ex | 
			Robot log: 'ERROR Turning off LED for ', id printString, ' - ', ex description]! !

!Servo methodsFor: 'updating' stamp: 'Jon 12/22/2023 07:27'!
turnOnLedUsing: aBioloidInterface

	[aBioloidInterface writeOneByteRegister: id at: aBioloidInterface class axLed data: 1]
		on: BusError do: [:ex | 
			Robot log: 'ERROR Turning on LED for ', id printString, ' - ', ex description]! !

!Servo methodsFor: 'updating' stamp: 'Jon 11/27/2023 17:26'!
updatePositionUsing: aBioloidInterface

	[position := aBioloidInterface readTwoByteRegister: id at: aBioloidInterface class axPresentPosition] 
		on: BusError do: [:ex | 
			Robot log: 'ERROR Updating servo position ', id printString, ' - ', ex description]! !

!Servo methodsFor: 'updating' stamp: 'Jon 12/22/2023 08:50'!
updateTemperatureUsing: aBioloidInterface

	[temperature := aBioloidInterface readTwoByteRegister: id at: aBioloidInterface class axPresentTemperature] 
		on: BusError do: [:ex | 
			Robot log: 'ERROR Updating servo temperature ', id printString, ' - ', ex description]! !

Object subclass: #ServoController
	instanceVariableNames: 'robot interpolatingCycleCount interpolating bus'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-Support'!

Object subclass: #URCInterface
	instanceVariableNames: 'port robot receiveProcess receiveProcessDone receiveProcessFinished incomingBuffer portAccess'
	classVariableNames: ''
	poolDictionaries: ''
	category: 'Roz-URC'!

!URCInterface class methodsFor: 'instance creation' stamp: 'Jon 4/25/2024 15:03'!
on: aRobot

	^self new
		robot: aRobot;
		yourself! !

!URCInterface class methodsFor: 'accessing' stamp: 'Jon 4/25/2024 19:34'!
portName

	^'/dev/ttyAMA0'! !

!URCInterface methodsFor: 'interfacing' stamp: 'Jon 4/25/2024 16:26'!
close

	receiveProcess notNil
		ifTrue: [
			receiveProcessDone := true.
			receiveProcess := nil].

	"Wait for the receive process to finish completely before closing the port."
	[receiveProcessFinished] whileFalse: [(Delay forMilliseconds: 100) wait].

	port notNil
		ifTrue: [
			port close.
			port := nil.
			portAccess := nil].! !

!URCInterface methodsFor: 'initializing' stamp: 'Jon 4/25/2024 16:27'!
initialize

	receiveProcessDone := false.
	receiveProcessFinished := false.
	incomingBuffer := ''.
	portAccess := Mutex new.
! !

!URCInterface methodsFor: 'interfacing' stamp: 'Jon 4/25/2024 16:27'!
open: portName

	self initialize.
	port := SerialPort new
		baudRate: 1000000;
		openPort: portName;
		yourself.

	self setupReceiveProcess! !

!URCInterface methodsFor: 'interfacing' stamp: 'Jon 4/25/2024 15:42'!
processIncomingData: aString

	| index |
	incomingBuffer := incomingBuffer, aString.
	index := incomingBuffer indexOf: Character lf.
	index > 0
		ifTrue: [
			self processPacketString: (incomingBuffer copyFrom: 1 to: index - 1).
			incomingBuffer := incomingBuffer copyFrom: index + 1 to: incomingBuffer size]! !

!URCInterface methodsFor: 'interfacing' stamp: 'Jon 4/25/2024 15:18'!
processPacket: aDictionary

	robot processUrcPacket: aDictionary! !

!URCInterface methodsFor: 'interfacing' stamp: 'Jon 5/21/2024 18:41'!
processPacketString: aString

	| packet |
	packet := [Json readFrom: aString readStream]
		on: Error do: [:ex |
			Robot log: 'ERROR parsing JSON packet: ', ex description for: 'ERROR'.
			ex return: nil].
	packet notNil
		ifTrue: [
			Robot log: 'Got JSON Packet: ', aString for: 'URC'.
			self processPacket: packet]! !

!URCInterface methodsFor: 'accessing' stamp: 'Jon 4/25/2024 15:03'!
robot

	^robot! !

!URCInterface methodsFor: 'accessing' stamp: 'Jon 4/25/2024 15:03'!
robot: aRobot

	robot := aRobot! !

!URCInterface methodsFor: 'interfacing' stamp: 'Jon 5/12/2024 09:28'!
runReceiveProcess

	[receiveProcessDone] whileFalse: [
		| data |
		portAccess critical: [data := port readString].
		data notEmpty
			ifTrue: [self processIncomingData: data].
		Processor yield].

	receiveProcessFinished := true.! !

!URCInterface methodsFor: 'interfacing' stamp: 'Jon 5/21/2024 18:44'!
sendPacket: aDictionary

	| packetString |
	packetString := [(Json render: aDictionary), (String with: Character lf)]
		on: Error do: [:ex |
			Robot log: 'ERROR converting Dictionary to JSON: ', ex description for: 'URC'.
			ex return: nil].
	packetString notNil
		ifTrue: [portAccess critical: [port nextPutAll: packetString]]! !

!URCInterface methodsFor: 'interfacing' stamp: 'Jon 4/25/2024 20:47'!
setupReceiveProcess

	receiveProcess := [self runReceiveProcess] forkAt: Processor userSchedulingPriority! !
