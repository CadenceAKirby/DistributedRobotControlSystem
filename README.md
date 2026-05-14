OVERVIEW:

In this project, there exist a series of robots at unique start positions, and some number of stackable payloads spread out across a square map. The robots must coordinate without a central planner through a central, unreliable network (messages may be dropped, duplicated, reordered, or delayed) to move all payloads to their correct goal positions without colliding with each other. 

PROTOCOL:

For a robot to move to any square outside of its base position, it must acquire a time-bounded lease containing a set of positions that that robot can safely occupy as long as that lease is live. Two invariants guarantee that no two active leases will ever intersect (contain at least one identical position). 

1.) In order for a robot R to acquire a lease A, a majority of robots must ack R's request to acquire A, and then reject any other request for any other intersecting leases for as long as A is active. Because two majorities must have at least one robot in common, no two robots can acquire intersecting leases. 

2.) All ackers of a lease keep an independent timer for their copy of that lease. The original lease (the owner's copy) must expire before any of the ackers' copies of that lease expires. This ensures that as long as the owner's lease is active, no other robots will be able to acquire intersecting leases. 





SIMULATION ASSUMPTIONS: 
- Clock drift is bounded to known values, all robots start missions with perfectly synchronized clocks

- Robots can only load the topmost payload in a stack

- Robots can traverse through payloads at any time

FUTURE IMPROVEMENTS
- robots can sense one block in all directions, so if a robot dies or runs out of lease time it can safely stop until another robot comes to bring it back online. 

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

Design decision: terminate lease message or just try to acquire a new lease and let other robots deduce that the previous lease has been terminated. Decided to explicitly terminate lease. 
Problem with second approach: Say robot A is done with lease 1 and tries to acquire lease 2, which would let robot B know that 1 is done. However, B may not ack for 2 because it contradicts with 1. Therefore, B won't find out that 1 is done until it times out. 

TODO: replace runtime errors with more lively behavior

Optimization: robots deal with multiple payloads in one lease
Code cleanup: make known lease not store a lease because lease stores extra things we dont need 
and don't have in known leases. 


Bug: if payload starts at wrong layer but right position we need to move it off of that position temporarily. 
Bug: we greedily narrow down to one payload candidate, but if that payload candidate cannot be moved yet due to a layering blocking, no progress will be made. This happened specifically when a payload needed to move just one position. This distance was so short that all robots tried to go after this lease because it was the shortest result from the search. First attempt solution: integrate these checks during candidate selection. The chosen candidate should have its destination spot open and ready to receive
Bug: Once there are few payloads remaining, all robots aggressively try to go after that payload and nobody can end up acquiring the lease. First attempt: If my lease is rejected and I try to go after that lease again, I need to pay a hefty backoff if that the holder of that lease has more priority than me (priority determined by id)
Bug: a payload needs to move one square away, but its preceding layer is not in place. Since our pruned halfway path is only calculated from payload start to payload end. The payload will never be able to moved temporarily so that its preceding layer underneath it can be put in place. First attempt fix: prune the halfway path once it is a full path from robot start.
Bug: oscillating between intermediate dropoff positions. 

TODO: right now I believe my protocol assumes that we never stack payloads in intermediate states (verify this). However since robots can have outdated payload information this is not always true. If we want to enforce this invariant it has to be done on the fly and not during lease acquisition

Bug: killing lease on one negative ack lets stale data hinder lease acquisition and led to deadlock
Fix: only kill lease on majority nacks

Bug: Intermediate staging areas creating cycles where no payload can be moved. Solution: don't stage payloads at spots that will end up being goal positions for any payload. 

TODO: send terminated leases? make sure we are merging to have the most recent one if so
 - For now I am not sending terminated leases

 BUG: using manhattan distance as a proxy for staging locations fails leads to stalls sometimes 
 because it does not account for walls