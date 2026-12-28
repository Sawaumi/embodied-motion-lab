// Reuse V4 movement and contact invariants with the V5 controller.
import {Pursuit} from '../src/controller.js'
import {verifyChase} from './pursuit-cases.js'
verifyChase(Pursuit)
