declare module 'node-pid-controller' {
  export default class PIDController {
    constructor(kp: number, ki: number, kd: number);
    setTarget(target: number): void;
    update(measured: number): number;
    setDt?(dt: number): void;
  }
}
