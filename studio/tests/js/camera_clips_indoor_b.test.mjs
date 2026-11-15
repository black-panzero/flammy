// The independently drawn camera clips (dark, frozen, ball, floor changes, exposure), played into perception + navigation. See clip_tests.mjs.
import { clipTests } from './clip_tests.mjs';
clipTests(s => s.family === 'indoor' && !['open', 'approach', 'samecolour', 'side'].includes(s.kind));
