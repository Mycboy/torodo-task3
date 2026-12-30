# Start here: Task 3, Valve Timing Planner for a Sorter

This is all you need for your certificate. `README.md` describes the full version. It is optional, for those who want to do more.

## Steps

1. **Understand the machine.** Grains fall past a camera and then past 64 small air valves. A bad grain needs a puff of air at the right moment. The file line2_flight.csv in starter/data/config says how long a grain falls to each valve.
2. **Read the times.** Write a C++ program that reads this file. The times are in microseconds: 1,000,000 are one second.
3. **Make 12 bad grains.** Write your own small CSV file with 12 grains: the time when the camera saw it, and the valve (0 to 63). Let two grains fall past the same valve shortly after each other.
4. **Work out the puffs.** Middle of the puff = camera time + falling time. The valve opens 1,000 microseconds before and closes 1,000 after.
5. **Join puffs.** If two puffs of the same valve overlap, make one longer puff. Print all puffs sorted by time.
6. **Test and explain.** Work out two puffs by hand and compare. Write 5 to 8 sentences: what does the program do, and why is a late puff bad?

## What you submit

- One public GitHub link with the code, your file with 12 grains, the list of puffs and a README

Write this title at the top of your work: **Task 3: Valve Timing Planner for a Sorter**

Paste one link that opens without signing in into Task 3 on your Torodo dashboard. More links go into the note for your reviewer.

## What your reviewer looks for

- Two puffs were worked out by hand and are the same.
- Overlapping puffs of one valve are joined.
- The README says how to compile and start it.
