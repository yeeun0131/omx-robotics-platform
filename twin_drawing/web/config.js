// 관절 범위(도)와 기본 자세. 여기만 고치면 슬라이더에 반영됩니다.
//
// 공식 URDF의 범위는 모두 ±360°라서 실제 한계로 쓸 수 없습니다. 대신
// ROBOTIS omx_f.ros2_control.xacro의 모터 위치 제한값을 각도로 바꿨습니다.
//   각도 = (모터값 - 2048) * 360 / 4096
//   joint2: 830~3129, joint3: 1024~3140, joint4·5: 0~4095
// joint1은 공식 설정에 제한이 없어 화면에서만 ±180°로 둡니다.
// 그리퍼는 공식 키보드 조종 코드의 0~1.1 rad(63°)입니다.
// OMX-L은 공식 제한값이 없어 OMX-F와 같은 범위를 임시로 씁니다.
const arm = {
  joint1: [-180, 180],
  joint2: [-107, 95],
  joint3: [-90, 95.9],
  joint4: [-180, 179.9],
  joint5: [-180, 179.9],
};

const labels = {
  joint1: '1 베이스 회전', joint2: '2 어깨', joint3: '3 팔꿈치',
  joint4: '4 손목 굽힘', joint5: '5 손목 회전',
};

const poses = {
  '영점': [0, 0, 0, 0, 0, 0],
  '홈': [0, -90, 90, 90, 0, 0], // 공식 MoveIt 설정의 home (-1.57, 1.57, 1.57 rad)
};

export const ROBOTS = [
  { id: 'omx_f', title: 'OMX-F', role: '팔로워', colors: { dark: '#35e0ff', light: '#00a6c8', xmas: '#ffa24d' }, y: 0.2, tip: 'end_effector_link', leader: 'omx_l',
    limits: { ...arm, gripper_joint_1: [0, 63] }, labels: { ...labels, gripper_joint_1: '6 그리퍼' }, poses },
  { id: 'omx_l', title: 'OMX-L', role: '리더', colors: { dark: '#ffa53d', light: '#f0641e', xmas: '#ff3d47' }, y: -0.2, tip: null,
    // 공식 설정에서 리더 그리퍼는 팔로워와 부호가 반대입니다 (reverse_joints).
    limits: { ...arm, gripper_joint_1: [-63, 0] }, labels: { ...labels, gripper_joint_1: '6 트리거' }, poses },
];
