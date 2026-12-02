## ImitatedPhysics
VMC Mod等で使用するためのPhysBoneの代替スクリプトです。  

## AIに関する免責事項
本プロジェクトは、AIの支援を受けて開発しています。
揺れ方のチェックや、PhysBoneの挙動の再現性の確認、揺れ具合の最終調整にAIを使用しています。
もしAIの利用が許容できない場合は、本プロジェクトのご利用をお控えください。

## Components
### Imitated Physics
VRC PhysBoneの挙動を模倣するコンポーネントです。
あくまで模倣であり、VRC PhysBoneの完全な再現ではありません。

### Imitated Physics Collider
VRC PhysBone Colliderの挙動を模倣するコンポーネントです。
"IsAvatar"設定は、VRC Avatar Descriptorによって自動生成されるボディコライダーの挙動を模倣します。

### Imitated Constrate
VRC Constraintsをモデルにしたコンポーネントです。
Unity Constraintsでは再現できない機能、例えばPhysBonesとの計算タイミングの同期などを提供するために実装されています。  