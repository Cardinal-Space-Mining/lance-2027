// How the ground is stored: columns of 2 cm, in chunks of 64 x 64 that are made
// and uploaded one by one. The store wraps around after 1024 columns (20 m), so
// the map may go anywhere.

export const SIDE = 64;
export const ACROSS = 16;
export const AREA = SIDE * SIDE;
export const SLOTS = ACROSS * ACROSS;

// What a column is. A chunk that was never uploaded is all 0
export const UNKNOWN = 0;
export const SEEN = 1;
export const FILLED = 2; // a small hole between columns that were seen
export const HATCHED = 3; // drawn, but as what nobody has seen

// How many columns from known ground holes are filled and hatched. Columns
// further out only hold the edge
export const HOLE = 4;
export const HATCH = 10;
export const SKIRT = 12;
export const WIDE = SIDE + 2 * SKIRT;

// What the robot thinks of the ground, in cells of 5 cm, wraps after 25 m
export const PLAN_CELLS = 512;
export const PLAN_CELL_M = 0.05;
