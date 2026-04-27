Assumptions: 
- robots can sense one block in all directions
  => collisions can still happen if both robots move one direction forward at same time

- clock drift is bounded to a fixed number of ticks
   => 

- robots can communicate with a fool-proof method if one block away (no network issues)
  => if robot dies in the middle of a lease it should just go idle until another robot comes to help it 

Design considerations:
  - Quorum based leasing
      - Lease needs to be significantly long to allow robots enough time to acquire majority but once a robot grants a lease it needs to wait until it expires until a grants another one. This could lead to large periods of deadlock
      - 

Two main designs
  Paxos with no leaders for lease (need a majority of prepares and then a majority of accepts ) 

  vs 

  Lease starts as soon as a robot proposes, can actually take action when it hears from a majority

  I am opting for second because in both cases we are going to struggle with some sort of clock comparison to handle the fact that if a robot dies in the zone it needs to become idle so another robot can come save it

  Assumption: we can only make progress so long as the majority of robots can communicate with each other

  Assumption: we can use local clocks if we build in margin for clock drift because we don't need super fine-grained synchronization and missions are short enough where drift will not be too bad throughout the span of the mission

  Assumption: all paths must be calculated from robot's base point because when we return home we just reverse the way we came. 

  Started with no parallel nodes, refactored to parallel nodes because I want physical actions to occur with less frequency than messaging

  Should I lease ack with all of the leases the acker knows about, or just the ones that conflict? I am going to ack with all leases so that the receiver of the ack has the most information with which to design a reroute. 


Original design: robots start with personal area that only they can operate in. I ditched this because then if that robot dies then no progress can be made.

Original design: robots greedily take leases that minimize total trip distance. Problem, this leads to lots of blocking. Solution: robots can be content with moving payload at least halfway. Future improvement: consider leases that explicitly minimize blocking. 

Design decision: terminate lease message or just try to acquire a new lease and let other robots deduce that the previous lease has been terminated. Will implement first option due to lease staging so robots can clear leases right away. 

TODO: make sure all lease durations are being decreased each time we adjust the local clock
TODO: when do we transition from lease pending to an actual move?
TODO: need to process lease requests in certain order (if we have two conflicting leases which 
one should get the affirmative ack?)
TODO: If we get right up to a payload destination and there is already a payload there we need to do a premature drop
TODO: replace runtime errors with more lively behavior