OVERVIEW:

In this project, a series of robots start at unique start positions, and must move a number of stackable payloads spread out across a square map. The robots must coordinate without a central planner through an unreliable network (messages may be dropped, duplicated, reordered, or delayed) to move all payloads to their correct goal positions without colliding with each other. 

DEPENDENCIES:

  To build and run the simulator, install:
    - `g++` with C++17 support
    - `make`
    - `cmake`
    - SFML development libraries (`sfml-graphics`, `sfml-window`, and `sfml-system`)
    - yaml-cpp development library (`yaml-cpp`)
    - Protocol Buffers compiler and C++ development library (`protoc` and `protobuf`)

BUILDING AND RUNNING:

  Compile the simulator from the repository root:
    ```sh
    make
    ```

  This builds the `sandbox` executable. It also runs `protoc` for `src/messages.proto` when needed and builds the bundled BehaviorTree.CPP library in `./BehaviorTree.CPP/build`.

  To remove generated build files:
    ```sh
    make clean
    ```

  To run the default hand-built mission, create or edit `src/mission.yaml`, then run:
    ```sh
    ./sandbox
    ```

  To run a numbered hand-built mission, create or edit `src/mission<N>.yaml`, then pass the number:
    ```sh
    ./sandbox 1
    ./sandbox 4
    ```

  Mission files are YAML files with `grid`, `robots`, `payloads`, and optional `network`, `fuelStations`, and `terrain` sections. Robot ids must start at `0` and increase by `1`, payloads cannot start on robot base positions, and the grid must be square. See `src/mission1.yaml` through `src/mission4.yaml` for examples.

  For more simulator options:
    ```sh
    ./sandbox --help
    ```

  Use the stress tester after compiling `sandbox`:
    ```sh
    python3 stress_runner.py 10
    ```

  For all simulator options:
    ```sh
    python3 stress_runner.py --help
    ```

  The stress tester generates randomized temporary `src/mission.yaml` files in isolated worker directories and runs `sandbox` in stress-test mode by default. If a run fails, it saves the generated mission and output under `stress_failures/`. To replay the newest saved failure:
    ```sh
    ./sandbox --stress-failure
    ```

PROTOCOL:

  For a robot to move to any square outside of its base position, it must acquire a time-bounded lease containing a set of positions that that robot can safely occupy as long as that lease is live. Two invariants guarantee that no two active leases will ever intersect (contain at least one identical position). 

  (1.) In order for a robot R to acquire a lease A, a majority of robots must ack R's request to acquire A, and then reject any other request for any other intersecting leases for as long as A is active. Because two majorities must have at least one robot in common, no two robots can acquire intersecting leases. 

  (2.) All ackers of a lease keep an independent timer for their copy of that lease. The original lease (the owner's copy) must expire before any of the ackers' copies of that lease expires. This ensures that as long as the owner's lease is active, no other robots will be able to acquire intersecting leases. 

  Robots store global mission data like map size, terrain locations, robot base positions, etc. They also store their own local beliefs about payload locations and leases they are aware of. Finally, they store specific state about themselves such as their current task and local clock. 

  Lease Acquisition and Lifespan:
    1. Create set of available squares (squares that are not base positions, terrain, or are currently held by a lease)
    2. Find collection of payloads that are eligible to be moved (at the top of a stack, not at their goal position, are currently located on an available squar)
    3. Run BFS search to find paths from robot base position to payload pickup positions, to payload pickup goals using only available squares. If we cannot create a path that takes the payload all the way to its goal, we take it to some intermediate position that is at least closer to its goal to maximize robot parallelism. Choose the payload with the shortest total path length but prioritize paths that take the payload all the way to its final goal.
    4. If the robot has already tried to acquire a lease for that same payload at that same pickup position, the lease attempt must wait some amount of time (calculated using an exponential backoff algorithm) to reduce lease competition among robots.
    5. A formal lease attempt is created and the lease timer for the owner starts immediately. The lease time is proportional to the number of squares in the lease's path. 
    6. Lease requests are sent to the other robots. If a majority of robots ack the request, the lease is acquired. If a majority of robots nack the request, or some threshold of time passes before a majority can nack the request, the lease is killed and the robot sends lease termination messages to all robots. 
    7. If the lease is acquired, the robot checks if there is enough lease time remaining to move the payload and return to base. If not it kills the lease and sends lease termination messages. 
    8. If there is enough time the robot moves to the payload, loads it, carries it to the destination, and then returns to base. Upon returning to base it kills the lease and sends lease termination messages. 

  Control Flow:
    Each robot is associated with a behavior tree for control flow. Each tree stores a Robot object that its nodes can access and call Robot methods on. For every simulation tick, the renderer ticks each behavior tree consecutively. Robots do not have access to each other's state, nor do they have access to the objective simulation state, although at each tick the robot's can collect information from squares adjacent to their current position. 

  Messages:
    Robots send messages to each other using Protocol Buffers through a simulated network managed by the simulation engine. In each tick, robots construct messages and load them in their outbox. After all robots' behavior trees have been ticked, the engine collects the messages from the robots' inboxes, applies network conditions (drops, duplications, reorders, and delays) and then pushes each message to the correct robot inbox. Robots handle messages idempotently by using unique message and lease ids. 

  Clock:
    Each robot maintains its own local clock and a constant clock rate, randomly generated at the onset of the simulation. With each simulation tick, each robot increments its clock by its clock rate, and decrements all lease timers by its clock rate. Robots are aware of the upper and lower bounds of clock rates, so margin can be built in to account for worst-case clock drift. 

  Payload State: 
    Robots can have stale views of payload state because of the imperfect network. To best minimize this, robots send updated payload locations after they move a payload, and also send periodic payload updates on a timer. Merging payload locations is handled using a lamport clock which is incremented each time a robot moves a payload. 

SOME NOTABLE BUGS:
  (1.) When there was only one payload left all robots tried to go after that payload and nobody could end up getting a majority to acquire the lease. 

  Solution: If a robot tries to go after the same payload pickup location more than once, it needs to pay a backoff cost, where it waits some period of time before sending out lease requests.

  (2.) Payload starts at the correct position but is in the wrong layer. 

  Solution: After the BFS, we need to check for this edge case. If it exists we need to manually draw a route where the robot retraces its steps to the payload pickup site and drops the payload off at the first available square. 

  (3.) Updating lamport clock from a robot's sensor observation of a payload location.

  Solution: don't do this. Even though it seems we should update this fresh payload information, we do not know the correct lamport clock stamp to assign to this payload state. If a robot simply increments its current lamport clock stamp for that payload it breaks the causal dependency of the stamp. 

  (4.) Robots greedily go after leases that minimize total trip distance. However this leads to lots of blocking and greatly reduces the robots' ability to work in parallel. 
  
  Solution: robots can be content with moving payload to intermediate staging areas, so long as the payload is getting closer to its destination. 

  (5.) Intermediate staging areas were creating dependency cycles where no payload could be moved because A needed B to move, B needed C to move, and C needed A to move.

  Solution: don't stage payloads at locations that will end up being goal positions for any payload. 

DESIGN DECISIONS: 

  In a lease nack should a robot send just the leases that conflict with the lease request, or all of its known leases? I elected to send just the conflicting leases to minimize network traffic, thinking that I could always upgrade the messages later to include all known leases if robots were having trouble acquiring leases. 

  Should robots explicitly terminate lease messages or should they just try to acquire a new lease and let other robots deduce that the previous lease has been terminated. I elected to explicitly terminate lease messages because sometimes a robot would not be able to immediately pursue another lease, meaning that the other robots would maintain knowledge of old leases for longer than necessary. This led to them nacking many leases that should have been acked. 

  Should robots kill a lease attempt from one nack or wait until they receive a majority of nacks. I initially had robots kill a lease attempt from a single nack, and this worked well when network conditions were not very hostile. However, with more unreliable network conditions robots were nacking lease attempts based on stale information which hindered lease acquisition and led to deadlock. Using a nack majority worked better overall for liveness. 


SIMULATION ASSUMPTIONS: 
- Clock drift is bounded to known values, all robots start missions with perfectly synchronized clocks
- Robots can only load the topmost payload in a stack
- Robots can travel through payloads at any time

FUTURE IMPROVEMENTS
- Implement fuel and refueling as another simulation aspect
- Give robots a non-zero probability to break down during the mission. Our protocol already is set up to handle this safely because robots can sense one block in all directions. If a robot dies or runs out of lease time it can safely stop until another robot comes to bring it back online. 
- Increase complexity of lease acquisition algorithm to try to minimize blocking. For example, try to acquire leases that still leave paths for other robots to go after other payloads. 
- Replace runtime errors with more lively behavior
- Optimize so that robots deal with multiple payloads in one lease
