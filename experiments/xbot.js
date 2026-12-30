import {readFileSync} from 'node:fs'
import {Vector3} from 'three'
import {makeModel} from '../src/solver.js'

// Xbot's local translations are in centimetres. Use the same skeleton
// and fixed step as the live player for solver-only experiments.
const file=readFileSync('assets/Xbot.glb')
const json=JSON.parse(file.toString('utf8',20,20+file.readUInt32LE(12)))
const offsets={}
for(const n of json.nodes){
 if(n.translation)offsets[n.name.replace('mixamorig:','')]=new Vector3(...n.translation).multiplyScalar(.01)
}
export const model=makeModel(offsets)
export const dt=1/120
