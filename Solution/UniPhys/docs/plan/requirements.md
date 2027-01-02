# 要件の達成状況（2027-01-02）

要件の本文は [Project.md](../Project.md) §2.1（F）と §2.6（N）。

「達成」は、機能があり、その動きを確かめる自動テストがあること。誤差が 1% 以内か、実時間で動くか（§1.6 の柱の合格）は、段階1から別に測る。

達成 44、未達 3、未確認 2（全 49）。

| 要件 | 状態 | 根拠 |
| --- | --- | --- |
| F-01 | 達成 | SceneEditorTests、ApiTests |
| F-02 | 達成 | SchemaTests、SensorTests、SceneEditorTests |
| F-03 | 達成 | MeshFileTests、UiTests（取り込み） |
| F-04 | 達成 | FemTests、GprTests |
| F-05 | 達成 | CameraFollowTests、UiTests |
| F-06 | 達成 | RayTracerTests、OpticsCheckTests、RigidGravityTests、RelativityTests |
| F-07 | 未達 | 転がり抵抗、布と薄い板、性質の違う液体、濡れ方が無い（仕様07）。段階3 |
| F-08 | 達成 | OutputTests（録画）。NVENC は未確認 |
| F-09 | 達成 | OutputTests（CSV）、UiTests（グラフ） |
| F-10 | 達成 | SceneEditorTests、RigidTests |
| F-11 | 達成 | ApiTests（Pick） |
| F-12 | 達成 | GizmoTests、ApiTests |
| F-13 | 達成 | SceneSerializerTests |
| F-14 | 達成 | UiTests（日英） |
| F-15 | 達成 | ApiTests、UiTests（一時停止中の編集） |
| F-16 | 達成 | OutputTests（静止画） |
| F-17 | 達成 | GroupFileTests |
| F-18 | 達成 | ConvexHullTests |
| F-19 | 達成 | OutlineMeshTests |
| F-20 | 達成 | SceneJointTests、UiTests |
| F-21 | 達成 | JointMotorTests |
| F-22 | 達成 | ApiTests（見本のグループ） |
| F-23 | 達成 | JointPoserTests |
| F-24 | 達成 | JoinedMeshTests |
| F-25 | 達成 | RigidBatchTests。実機の速さの記録あり（R-160） |
| F-26 | 達成 | PpoTests、SacTests、PolicyTests（カメラの観測）。カメラの学習の成功率（L-6）は未測定 |
| F-27 | 達成 | SensorTests、CameraBatchTests |
| F-28 | 達成 | StructureTests |
| F-29 | 未達 | 一部の組み合わせは断る（性質の違う液体、弾性体につなぐ関節、アンテナと磁石） |
| F-30 | 未確認 | 常時レイトレースと CPU の粗さのテスト（SmoothTests）はある。GPU で動いている間の粗さは未確認（R-190） |
| F-31 | 達成 | CodeNameTests |
| F-32 | 達成 | UserWorldTests |
| F-33 | 達成 | LearningTests（E2E） |
| F-34 | 達成 | ApiTests（作ったメッシュの配置） |
| F-35 | 達成 | TimelineTests、LifetimeCombinedTests |
| F-36 | 達成 | ApiTests（Replay） |
| F-37 | 達成 | TrailTests |
| F-38 | 達成 | RelativityTests |
| F-39 | 達成 | SwimmerTests |
| F-40 | 達成 | CommandTests、SteeringTests |
| F-41 | 達成 | PushTests |
| F-42 | 達成 | CheckTests |
| N-01 | 達成 | 全テストが CPU アクセラレータで動く |
| N-02 | 未確認 | 実機の GPU での一致を確かめる自動テストは無い。2027-01-02 に全場面を GPU で動かし、確かめの値は CPU とほぼ一致（担当の報告） |
| N-03 | 未達 | 支点や、固定した物につないだ関節のある場面の運動量を数えていない |
| N-04 | 達成 | SceneWorldTests（近似の一覧） |
| N-05 | 達成 | SchemaTests |
| N-06 | 達成 | SchemaTests |
| N-07 | 達成 | ApiTests（描画の速さによらず同じ状態） |
