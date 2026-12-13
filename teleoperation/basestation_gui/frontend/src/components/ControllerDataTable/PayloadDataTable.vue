<template>
  <div class="flex flex-col gap-1 h-full">
    <div class="flex justify-between items-center pr-2 py-0">
      <h4 class="component-header">Payload State</h4>
      <button class="btn btn-icon-sm !h-6 !w-6 btn-outline-info" @click="legendModal?.open()">
        <i class="bi bi-info-circle"></i>
      </button>
    </div>
    <div class="overflow-x-auto scroll flex-1">
      <table class="table compact-table w-full">
        <thead>
          <tr>
            <th>Joint</th>
            <th>State</th>
            <th>Err</th>
            <th>Pos</th>
            <th>Vel</th>
            <th>Cur</th>
            <th>Lim</th>
          </tr>
        </thead>
        <tbody>
          <tr v-for="j in joints" :key="j.id" :class="stale ? 'row-no-data' : stateRowClass(stateFor(j.id), errorFor(j.id))">
            <td class="font-bold">{{ j.label }}</td>
            <td>{{ formatState(stateFor(j.id)) }}</td>
            <td>{{ formatError(errorFor(j.id)) }}</td>
            <td class="numeric-col"><span v-html="formatNumber(fieldAt(data.positions, j.id), 3, 2, true)"></span></td>
            <td class="numeric-col"><span v-html="formatNumber(fieldAt(data.velocities, j.id), 3, 2, true)"></span></td>
            <td class="numeric-col"><span v-html="formatNumber(fieldAt(data.currents, j.id), 3, 2, true)"></span></td>
            <td>{{ formatLimit(fieldAt(data.limitsHit, j.id)) }}</td>
          </tr>
        </tbody>
      </table>
    </div>
    <StateMappingModal ref="legendModal" />
  </div>
</template>

<script lang="ts" setup>
import { ref } from 'vue'
import { useControllerMessage, formatState, formatNumber, formatLimit, formatError, stateRowClass } from '@/composables/useControllerState'
import StateMappingModal from '@/components/StateMappingModal.vue'

const legendModal = ref<InstanceType<typeof StateMappingModal> | null>(null)

const { stale, data } = useControllerMessage({
  topic: 'payload_controller_state',
  messageType: 'ControllerStateMessage',
})

const joints = [
  { id: 'joint_y', label: 'Joint Y' },
  { id: 'joint_z', label: 'Joint Z' },
]

function indexFor(id: string): number {
  return data.value.names.indexOf(id)
}

function fieldAt<T>(arr: T[], id: string): T | undefined {
  const i = indexFor(id)
  return i >= 0 && i < arr.length ? arr[i] : undefined
}

function stateFor(id: string): string | undefined {
  return fieldAt(data.value.states, id)
}

function errorFor(id: string): string | undefined {
  return fieldAt(data.value.errors, id)
}
</script>
